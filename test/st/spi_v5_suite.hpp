/*
 * spi_v5_suite.hpp
 *
 * The test suite of ST's SPI, version 5 (brio/st/spi_v5.hpp): one set of
 * letters for every chip that carries the block, and for its model on a PC.
 * It judges the driver against the block's description, the manual's (RM0481
 * chapter 58) and the registers' (brio/st/regs/spi_v5.hpp), and it judges
 * nothing else: not the core that runs it, not its compiler, not the
 * family's other drivers. So a chip runs it once for the version, and a
 * second chip with the same block needs it only to prove its table.
 *
 * THE LINK is two instances of one chip on four wires, SCK, MISO, MOSI and
 * NSS, the first instance the host and the second the client. On a board
 * they are jumpers; on a PC they are SimPads::join().
 *
 * THE DESK is the type the suite is a template over, everything that is not
 * the block:
 *
 *     struct Desk {
 *         using Chip = ...;                  // the chip's table of the block (SpiV5Chip)
 *         using Clock = ...;                 // the program's clock, running, and
 *         static constexpr Clock clock{};    // one object of it
 *         static constexpr uint8_t host = 1, client = 2;              // the instances; the client's class
 *                                                                     // no smaller than the host's
 *         static constexpr SpiV5Pins<...> host_pins{...}, client_pins{...};   // SCK, MISO, MOSI, NSS; no RDY
 *         static constexpr Chip::PinSel dc{...};                      // a free pad, the host's D/C line
 *         static constexpr Chip::PinSel host_ready{...}, client_ready{...};   // RDY pads, or left empty
 *         static constexpr bool ready_wired = false;                  // whether a fifth wire joins them, and then
 *         static constexpr uint8_t spare = 3;                         // a third instance, its FIFO no less than half
 *                                                                     // the client's, and
 *         static constexpr Chip::PinSel spare_sck{...};               // a free pad for its SCK, asked with the fifth wire
 *         static constexpr SpiV5Clock fastest = SpiV5Clock::div8;     // what wires and pads can carry
 *         static constexpr Chip::SpiKernel second_kernel = ...;       // another source the clock runs,
 *                                                                     // or kernel_default for none
 *         static constexpr uint8_t no_kernel_code = 7;                // a selector's code that stops the clock
 *         static constexpr uint32_t kernel_permille = 17;             // the kernel clock's error on its figure
 *         using HostTx = ..., HostRx = ..., ClientTx = ..., ClientRx = ...;   // DMA engines, or Chip::NoEngine
 *         static uint32_t cycles();          // a counter at Clock::hz, 32 bits, that
 *                                            // interrupts masked for long do not stop
 *         static void idle();                // one turn of a wait with no register in it
 *         static bool pending(Chip::Irq);    // the interrupt controller's pending bit
 *         static void clear_pending(Chip::Irq);
 *         using Console = ...;               // where print() goes
 *         static inline ... bench;           // a TestBench, or anything with its verdicts' verbs
 *
 *         // What a desk may leave out; the checks that need it are skipped, and say so.
 *         static const uint8_t* nowhere(bool source);   // an address the host's engines cannot read
 *                                                       // from, or (false) write to
 *         static void starve(bool on);       // the host's receive channel suspended, and let go
 *         static void others(bool on);       // copies on channels no letter uses, one after another
 *                                            // for as long as idle() is called
 *         static bool others_right();        // after others(false): some were made, all exact
 *         static void divert_kernel(bool on);   // a selector ahead of both instances' own, moved off
 *                                               // the default source and back
 *     };
 *     using Suite = brio::SpiV5Suite<Desk>;
 *
 * The program binds Suite::host_isr() to the host instance's vector,
 * Suite::client_isr() to the client's, Suite::dma_isr() to every channel's,
 * with a fifth wire Suite::spare_isr() to the spare instance's, calls
 * Suite::letters() once and drives the bench's menu.
 *
 * TWO CLASSES. A chip may carry the block in two sizes (SpiV5Class), and the
 * letters take every width and depth from the host's. A program whose desk
 * has the larger proves the smaller with a second desk, its host an instance
 * of that class, and Suite::lesser() for a letter: the letters that move
 * frames, and no more.
 *
 * HOW A VERDICT STAYS INDEPENDENT OF THE CORE. The core is slower than the
 * wire in some images and on some chips, so no letter needs it to be quick:
 *
 *  - a BURST lives in the FIFOs: both ends counted and loaded first, the
 *    host started, nothing touched until EOT. The frames are the block's own
 *    work at any rate, and so is the time they take;
 *  - where a task must keep up by itself, a client in its interrupt, the rate
 *    is chosen by tempo() from the polling loop's cost, measured here;
 *  - a time is judged as the difference of two runs, in core cycles computed
 *    from the kernel clock's figure, within two turns of the polling loop
 *    that reads its end and the desk's error of that clock;
 *  - what the core costs is printed and fails nothing.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <optional>
#include <span>

#include "kernel/borrowed.hpp"
#include "st/spi_v5.hpp"
#include "util/dma_owner.hpp"
#include "util/print.hpp"
#include "util/register.hpp"

#include "suite_tools.hpp"

namespace brio {

template <typename Desk>
class SpiV5Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::pause;
    using Tools::say;
    using Tools::settle;
    using Tools::us;
    using Tools::wait;

    using C = typename Desk::Chip;
    using Regs = SpiV5Regs;
    using Cr1 = Regs::Cr1;
    using Cfg1 = Regs::Cfg1;
    using Cfg2 = Regs::Cfg2;
    using Sr = Regs::Sr;
    using Size = SpiV5DataSize;
    using Rate = SpiV5Clock;
    using Config = SpiV5Config;
    using Flag = SpiV5Flag;
    using Irq = SpiV5Interrupt;
    /// The two ends' resources.
    using H = SpiV5<C, Desk::host>;
    using P = SpiV5<C, Desk::client>;
    static_assert(P::max_bits >= H::max_bits && P::fifo_bytes >= H::fifo_bytes, "a client no smaller than its host");
    static constexpr bool one_class = P::max_bits == H::max_bits && P::fifo_bytes == H::fifo_bytes;
    /// The tasks over them. The host without engines and the host with them
    /// are two tasks on one instance: each letter init()s the one it uses.
    using Host = SpiV5Host<C, Desk::host, Desk::host_pins>;
    using DmaHost = SpiV5Host<C, Desk::host, Desk::host_pins, typename Desk::HostTx, typename Desk::HostRx>;
    using Client = SpiV5Client<C, Desk::client, Desk::client_pins>;
    /// The same with their RDY pads, where the desk names them (letter q).
    static constexpr auto with_ready(auto pins, typename C::PinSel pad) {
        pins.rdy = pad;
        return pins;
    }
    using Waiting = SpiV5Host<C, Desk::host, with_ready(Desk::host_pins, Desk::host_ready)>;
    using DmaWaiting = SpiV5Host<C, Desk::host, with_ready(Desk::host_pins, Desk::host_ready), typename Desk::HostTx,
                                 typename Desk::HostRx>;
    using Saying = SpiV5Client<C, Desk::client, with_ready(Desk::client_pins, Desk::client_ready)>;

    using HostSck = typename C::template Pad<Desk::host_pins.sck>;
    using HostMiso = typename C::template Pad<Desk::host_pins.miso>;
    using HostMosi = typename C::template Pad<Desk::host_pins.mosi>;
    using HostNss = typename C::template Pad<Desk::host_pins.nss>;
    using ClientSck = typename C::template Pad<Desk::client_pins.sck>;
    using ClientMiso = typename C::template Pad<Desk::client_pins.miso>;
    using ClientMosi = typename C::template Pad<Desk::client_pins.mosi>;
    using ClientNss = typename C::template Pad<Desk::client_pins.nss>;
    using DcPad = typename C::template Pad<Desk::dc>;

    static constexpr bool engines = Desk::HostTx::present;
    static_assert(engines == Desk::HostRx::present && engines == Desk::ClientTx::present &&
                      engines == Desk::ClientRx::present,
                  "the desk names all four DMA engines or none");
    static_assert(C::template engine_claimed<typename Desk::ClientTx,
                                             DmaOwner<DmaPeriph::spi, Desk::client, DmaSignal::tx>>());
    static_assert(C::template engine_claimed<typename Desk::ClientRx,
                                             DmaOwner<DmaPeriph::spi, Desk::client, DmaSignal::rx>>());

public:
    SpiV5Suite() = delete;

    static void letters() {
        static_assert(one_class, "the whole suite takes two instances of one class; lesser() takes two of two");
        auto& b = Desk::bench;
        b.letter('a', "the registers of every instance against their description, no wire", registers);
        b.letter('b', "the driver's verbs: what each writes, and what is refused", verbs);
        b.letter('c', "frames: four modes, both bit orders, 4 bits to the class's most, packed accesses", frames);
        b.letter('d', "the rates, the frame gap and the select's lead, timed", rates);
        b.letter('e', "the select: the client's input, the mode fault, the hardware outputs", select);
        b.letter('f', "the checksum: every length, both ends, and a wrong one", checksum);
        b.letter('g', "the TI protocol", ti);
        b.letter('h', "the overrun, finish() and suspend()", overrun);
        b.letter('i', "DMA: both ends on the engines, packed beats, the checksum", dma);
        b.letter('j', "the host task: every shape of a request, a refusal, a stall", host_task);
        b.letter('k', "the client task: its three runs and how each ends", client_task);
        b.letter('l', "one-way links, the single line turned round, the data pads swapped", one_way);
        b.letter('m', "the host task between requests: the ceiling, the bit order, a second init", host_life);
        b.letter('n', "the interrupt line, source by source", interrupts);
        b.letter('o', "a counted run: TSIZE, the FIFOs' depth and the packet's flags", counted);
        b.letter('p', "the under-run: the pattern, the frame repeated", underrun);
        b.letter('q', "RDY: a host that waits for its client", ready);
        b.letter('r', "a host that suspends itself on a full receive FIFO", self_suspend);
        b.letter('s', "a request on the engines cut short, and the one after it", cut_short);
        b.letter('t', "the client task's verbs, frame by frame, and its answer line", client_verbs);
        b.letter('u', "the kernel clock: a second source, none, and a selector ahead of it moved", kernel_clocks);
        b.letter('v', "the wire's end: the clock at rest, and held there by a disabled host", wires_end);
        b.letter('w', "a window cut in the middle of a frame, and when CTSIZE counts", cut_window);
        b.letter('x', "the engines in trouble: an address out of reach, a starved channel, other copies", trouble);
    }
    /// For a host of the smaller class, its client of either: what moves
    /// frames, at that class's widths and depth.
    static void lesser() {
        verbs();
        frames();
        dma();
        host_task();
        counted();
        self_suspend();
        second_source();
    }

    /// Letter q for a desk that has it alone.
    static void ready_letter() { ready(); }
    /// And letter w.
    static void cut_letter() { cut_window(); }

    // ---- what the vectors run ------------------------------------------------------

    /// The host instance's vector: the pump of the client's letters.
    static void host_isr() {
        if (pump_.live) {
            pump();
        }
    }
    /// The client instance's: the listener of the host's letters.
    static void client_isr() {
        if (dozer_.live) {
            doze();
            return;
        }
        if (!ear_.live) {
            return;
        }
        const bool dc = DcPad::read();
        while (const auto in = Client::poll()) {
            ear_.take(*in, dc);
            if (ear_.sent < ear_.due) {
                Client::write(word(End::client, ear_.sent, Client::bits()));
                ear_.sent = static_cast<uint16_t>(ear_.sent + 1u);
            }
        }
    }
    /// Every DMA channel's.
    static void dma_isr() {
        if constexpr (engines) {
            if constexpr (Desk::ready_wired) {
                if (waiting_) {
                    if (DmaWaiting::dma_isr()) {
                        ends_ = ends_ + 1u;
                    }
                    return;
                }
            }
            if (!by_hand_) {
                if (DmaHost::dma_isr()) {
                    ends_ = ends_ + 1u;
                }
                return;
            }
            host_flags_ = static_cast<uint8_t>(host_flags_ | Desk::HostRx::service());
            client_flags_ = static_cast<uint8_t>(client_flags_ | Desk::ClientRx::service());
            (void)Desk::HostTx::service();
            (void)Desk::ClientTx::service();
        }
    }
    /// The spare instance's, on a desk with the fifth wire: a lap of the
    /// sleeping client's time is over.
    static void spare_isr() {
        if constexpr (Desk::ready_wired) {
            lap_over();
        }
    }

private:
    // =============================================================================
    // The instruments
    // =============================================================================

    enum class End : uint8_t { host, client };

    static constexpr uint8_t width(Size d) { return spi_data_bits(d); }
    static constexpr Size size_of(uint8_t bits) { return *spi_v5_data_size_of(bits); }
    static constexpr uint32_t mask(Size d) { return width(d) == 32u ? ~uint32_t{0} : (uint32_t{1} << width(d)) - 1u; }
    static constexpr uint8_t access(Size d) { return spi_access_bytes(width(d)); }
    /// The frames a FIFO of this class holds.
    static constexpr uint8_t depth(Size d) { return static_cast<uint8_t>(H::fifo_bytes / spi_fifo_frame_bytes(width(d))); }
    static constexpr Size widest = size_of(H::max_bits);

    static constexpr std::array<SpiMode, 4> modes{SpiMode::mode0, SpiMode::mode1, SpiMode::mode2, SpiMode::mode3};
    static constexpr std::array<const char*, 4> mode_name{"mode 0", "mode 1", "mode 2", "mode 3"};
    static constexpr std::array<const char*, 8> rate_name{"kernel/2",  "kernel/4",  "kernel/8",   "kernel/16",
                                                          "kernel/32", "kernel/64", "kernel/128", "kernel/256"};

    /// Frame `i` of what an end sends. Half of the bits move from one frame to
    /// another and the two ends' streams differ, so a frame repeated, lost,
    /// reversed, or read one bit out of place is a different number.
    static constexpr uint32_t word(End from, uint32_t i, Size d) {
        return Tools::word(i + (from == End::client ? 0x0001'0000UL : 0u)) & mask(d);
    }

    /// A frame that is not what it should be, in the words a reader wants.
    static void differs(const char* where, uint32_t i, Size d, uint32_t got, uint32_t due) {
        say(where, " frame ", i, " of ", width(d), " bits: ", hex(got), " for ", hex(due));
    }

    // ---- time -----------------------------------------------------------------------

    /// The kernel clock both ends run on, and what lasts how long in core
    /// cycles by its figure.
    static constexpr uint32_t kernel_hz = C::template kernel_hz<typename Desk::Clock, Desk::host>(C::kernel_default);
    static constexpr uint32_t core_cycles(uint64_t kernel_cycles) {
        return static_cast<uint32_t>(kernel_cycles * Desk::Clock::hz / kernel_hz);
    }
    static constexpr uint32_t frame_cycles(Size d, Rate c) {
        return core_cycles(static_cast<uint64_t>(width(d)) * spi_division(c)) + 1u;
    }

    /// Wait for one of `flags` of S's status register, `cycles` at most.
    template <typename S>
    static bool until(uint32_t flags, uint32_t cycles) {
        return wait([flags] { return (S::status() & flags) != 0u; }, cycles);
    }
    /// What one turn of that wait costs this core, rounded up: the resolution
    /// of every time below. TIFRE never rises where no TI protocol runs.
    static uint32_t turn() {
        constexpr uint32_t looks = 64;
        const uint32_t t0 = Desk::cycles();
        uint32_t n = 0;
        (void)wait([&n] { return (H::status() & Sr::tifre) != 0u || ++n == looks; }, ~uint32_t{0});
        return (Desk::cycles() - t0 + looks - 1u) / looks;
    }
    /// The fastest rate the wires carry whose frame lasts `turns` turns of the
    /// polling loop or more on this core; nothing when even kernel/256 is too
    /// fast.
    static std::optional<Rate> rate_of(Size d, uint32_t turns) {
        const uint32_t need = turns * turn();
        for (uint8_t code = static_cast<uint8_t>(Desk::fastest); code < 8u; ++code) {
            if (frame_cycles(d, static_cast<Rate>(code)) >= need) {
                return static_cast<Rate>(code);
            }
        }
        return {};
    }
    /// The rate for an end that lives in its interrupt. It has one frame's
    /// time for an entry, some seven register accesses and the code around
    /// them, while the other end's loop runs on the same core: thirty turns
    /// hold them all.
    static std::optional<Rate> tempo() { return rate_of(Size::bits8, 30); }
    /// Longer than `n` frames take, whatever the core: the wire's time four
    /// times over, and a loop's worth of turns for each frame.
    static uint32_t patience(uint32_t n, Size d, Rate c) {
        return 4u * (n + 8u) * frame_cycles(d, c) + (400u + 40u * n) * turn();
    }

    // ---- the link -------------------------------------------------------------------

    /// Both instances out of their reset line, clocked, every pad let go.
    static void quiet() {
        pump_ = {};
        ear_ = {};
        dozer_ = {};
        ends_ = 0;
        C::Interrupts::disable(H::irq());
        C::Interrupts::disable(P::irq());
        HostSck::release();
        HostMiso::release();
        HostMosi::release();
        HostNss::release();
        ClientSck::release();
        ClientMiso::release();
        ClientMosi::release();
        ClientNss::release();
        DcPad::release();
        bring_up<H>();
        bring_up<P>();
    }
    template <typename S>
    static void bring_up() {
        S::bus_clock(true);
        S::reset();
        S::kernel_clock(C::template kernel_code<S::index>(C::kernel_default));
    }
    /// The three signal wires handed to the blocks. The host is configured
    /// first, and AFCNTR has it hold the clock where the mode rests it.
    static void wires() {
        HostSck::function(Desk::host_pins.sck.function, {.speed = Desk::host_pins.speed});
        HostMosi::function(Desk::host_pins.mosi.function, {.speed = Desk::host_pins.speed});
        HostMiso::function(Desk::host_pins.miso.function);
        ClientSck::function(Desk::client_pins.sck.function);
        ClientMosi::function(Desk::client_pins.mosi.function);
        ClientMiso::function(Desk::client_pins.miso.function, {.speed = Desk::client_pins.speed});
    }

    /// A host's configuration as the letters start from, and the client's half
    /// of a link with it: selected by SSI, but where a letter is about the pad.
    static constexpr Config calling(Rate c = Desk::fastest, Size d = Size::bits8, SpiMode m = SpiMode::mode0) {
        return {.mode = m, .bits = d, .clock = c, .keep_outputs = true};
    }
    static constexpr Config answering(Config c) {
        c.role = SpiRole::client;
        c.nss = SpiV5Nss::software;
        c.nss_active_high = false;
        c.software_select = true;
        c.keep_outputs = false;
        c.frame_gap = 0;
        c.select_lead = 0;
        c.receive_suspend = false;
        return c;
    }

    template <typename S>
    static void put(Size d, uint32_t v) {
        switch (access(d)) {
            case 1: S::write8(static_cast<uint8_t>(v)); break;
            case 2: S::write16(static_cast<uint16_t>(v)); break;
            default: S::write32(v); break;
        }
    }
    template <typename S>
    static uint32_t get(Size d) {
        switch (access(d)) {
            case 1: return S::read8();
            case 2: return S::read16();
            default: return S::read32();
        }
    }

    // ---- a burst ----------------------------------------------------------------------

    static constexpr uint8_t most = 16;
    using Frames = std::array<uint32_t, most>;

    /// What came of one: the frames each end took in, and the time from the
    /// host's start to EOT.
    struct Burst {
        bool ran = false;       ///< EOT at the host, and the wire at rest
        uint32_t cycles = 0;
        uint32_t host_flags = 0;     ///< SR as the run left it, before a frame is read
        uint32_t client_flags = 0;
        uint8_t heard = 0;      ///< by the client
        uint8_t answered = 0;   ///< by the host
        Frames at_client{};
        Frames at_host{};
    };

    template <typename S>
    static void load(End from, Size d, uint8_t n, uint32_t first = 0) {
        for (uint8_t i = 0; i < n; ++i) {
            put<S>(d, word(from, first + i, d));
        }
    }
    /// What stands in a receive FIFO, one frame a packet.
    template <typename S>
    static uint8_t unload(Size d, Frames& into) {
        uint8_t n = 0;
        while (n < most && (S::status() & Sr::rxp) != 0u) {
            into[n++] = get<S>(d);
        }
        return n;
    }
    /// The last edge is half a period after EOT where CPHA = 0: SCK's own pad
    /// says when it has gone.
    static bool at_rest(const Config& c) {
        const bool idle = c.format == SpiFrameFormat::motorola && spi_cpol(c.mode);
        return wait([idle] { return HostSck::read() == idle; }, patience(1, Size::bits8, c.clock));
    }

    /// Both ends configured, counted, enabled and loaded, the client first:
    /// false when the driver refused one of them.
    static bool stage(const Config& host, const Config& client, uint16_t n) {
        (void)H::finish(1);
        (void)P::finish(1);
        if (!H::configure(host) || !H::size(n) || !P::configure(client) || !P::size(n)) {
            return false;
        }
        wires();
        P::clear(Flag::clearable);
        H::clear(Flag::clearable);
        return P::enable();
    }
    /// The start and the wait for its end, timed.
    static void go(Burst& b, const Config& host, uint32_t n) {
        const uint32_t limit = patience(n * (1u + host.frame_gap / 4u), host.bits, host.clock);
        {
            typename C::Guard guard;   // nothing but the wire between the two readings
            const uint32_t t0 = Desk::cycles();
            H::start();
            b.ran = until<H>(Sr::eot, limit);
            b.cycles = Desk::cycles() - t0;
        }
        b.ran = at_rest(host) && b.ran;
        b.host_flags = H::status();
        b.client_flags = P::status();
    }
    /// `n` frames that cross with nothing of the core's in them; done() closes
    /// the two ends, which are left enabled.
    static Burst burst(const Config& host, const Config& client, uint8_t n) {
        Burst b;
        if (!stage(host, client, n)) {
            return b;
        }
        load<P>(End::client, client.bits, n);
        (void)H::enable();
        load<H>(End::host, host.bits, n);
        go(b, host, n);
        b.answered = unload<H>(host.bits, b.at_host);
        b.heard = unload<P>(client.bits, b.at_client);
        return b;
    }
    static Burst burst(const Config& host, uint8_t n) { return burst(host, answering(host), n); }
    static void done() {
        H::disable();
        P::disable();
    }

    /// The `n` frames of one end, or the first that is not right, said.
    static bool right(const char* where, End from, Size d, const Frames& got, uint8_t count, uint8_t n) {
        if (count != n) {
            say(where, " ", width(d), "-bit frames: ", count, " for ", n);
            return false;
        }
        for (uint8_t i = 0; i < n; ++i) {
            if (got[i] != word(from, i, d)) {
                differs(where, i, d, got[i], word(from, i, d));
                return false;
            }
        }
        return true;
    }
    /// Both ends of a burst exact, and neither with an error.
    static bool exact(const Burst& b, Size d, uint8_t n) {
        const uint32_t wrong = (b.host_flags | b.client_flags) & Flag::errors;
        if (!b.ran || wrong != 0u || (b.client_flags & Sr::eot) == 0u) {
            say("a burst of ", n, " times ", width(d), " bits: ran ", b.ran, ", host SR ", hex(b.host_flags), ", client SR ",
                hex(b.client_flags));
            return false;
        }
        return right("the client's", End::host, d, b.at_client, b.heard, n) &&
               right("the host's", End::client, d, b.at_host, b.answered, n);
    }

    // =============================================================================
    // a - the registers
    // =============================================================================
    // Each instance's registers after the RCC's reset, the bits that hold what
    // is written, those its class has not got, and those SPE and IOLOCK
    // protect (58.11). SPE stays down but for the last, CSTART and CSUSP are
    // never written, and SSM with SSIOP keeps the select inactive wherever
    // MASTER is set, so no mode fault is staged.

    template <typename S>
    static constexpr uint32_t absent(uint16_t offset) {
        if (offset == Cfg1::reg.offset) {
            return S::max_bits < 32u ? Cfg1::dsize.of(16) | Cfg1::crcsize.of(16) : 0u;
        }
        const bool wide = offset == Regs::Crcpoly::reg.offset || offset == Regs::Udrdr::reg.offset;
        return wide && S::max_bits < 32u ? 0xFFFF'0000u : 0u;
    }
    /// CFG1's DRDS on an instance whose manual has no sampling delay: a
    /// reserved bit there, which "must be kept at reset value" and of whose
    /// reading nothing is promised. So it is left out of what is judged.
    template <typename S>
    static constexpr uint32_t reserved(uint16_t offset) {
        return offset == Cfg1::reg.offset && !S::instance_class.sampling_delay ? Cfg1::drds.mask : 0u;
    }
    template <uint8_t n>
    static void registers_of() {
        using S = SpiV5<C, n>;
        static constexpr std::array<const char*, 8> name{"SPI1", "SPI2", "SPI3", "SPI4",
                                                         "SPI5", "SPI6", "SPI7", "SPI8"};
        auto& bench = Desk::bench;
        S::bus_clock(true);
        const bool gated_on = S::bus_clock();
        S::reset();
        auto* const block = reinterpret_cast<typename C::Word*>(&S::regs());
        const auto carried = [](const Register& r) {
            return r.bits(Access::port) == 0u && (S::has_i2s || r.offset != Regs::I2scfgr::reg.offset);
        };
        bool resets = true;
        bool holds = true;
        for (const Register& r : Regs::registers) {
            if (carried(r) && block[r.offset / 4u] != r.reset) {
                say(r.name, " after reset ", hex(static_cast<uint32_t>(block[r.offset / 4u])), " for ", hex(r.reset));
                resets = false;
            }
        }
        for (const Register& r : Regs::registers) {
            const uint32_t bits =
                r.bits(Access::rw) & ~reserved<S>(r.offset) & ~(r.offset == Cr1::reg.offset ? Cr1::spe.mask : 0u);
            if (!carried(r) || bits == 0u) {
                continue;
            }
            // Every writable bit up, then every one down. A frame or a checksum
            // of less than four bits is not one (58.11.3), so those two go
            // down to four.
            const uint32_t least = r.offset == Cfg1::reg.offset ? Cfg1::dsize.of(3) | Cfg1::crcsize.of(3) : 0u;
            const uint32_t due = bits & ~absent<S>(r.offset);
            block[r.offset / 4u] = bits;
            const uint32_t up = block[r.offset / 4u];
            block[r.offset / 4u] = least;
            const uint32_t down = block[r.offset / 4u];
            block[r.offset / 4u] = r.reset;
            if (up != due || down != least) {
                say(r.name, " wrote ", hex(bits), " read ", hex(up), " for ", hex(due), ", wrote ", hex(least), " read ",
                    hex(down));
                holds = false;
            }
        }
        if constexpr (!S::instance_class.sampling_delay) {
            S::regs().CFG1 = Cfg1::reg.reset | Cfg1::drds.mask;
            const uint32_t read = S::regs().CFG1;
            S::regs().CFG1 = Cfg1::reg.reset;
            say(name[n - 1u], ": CFG1 bit 24, the sampling delay its manual has not got, written 1 reads ",
                (read & Cfg1::drds.mask) != 0u ? 1u : 0u);
        }
        // Protected by SPE: each register keeps what it had.
        S::reset();
        const uint32_t cfg1 = Cfg1::dsize.of(8) | Cfg1::mbr.of(5) | Cfg1::crcsize.of(7);
        const uint32_t cfg2 = Cfg2::ssm | Cfg2::cpol;
        S::regs().CFG1 = cfg1;
        S::regs().CFG2 = cfg2;
        S::regs().CR1 = Cr1::ssi;
        S::regs().CR1 = Cr1::ssi | Cr1::spe;
        S::regs().CFG1 = cfg1 ^ Cfg1::mbr.mask;
        S::regs().CFG2 = cfg2 ^ Cfg2::cpha.mask;
        S::regs().CRCPOLY = 0x11Du;
        S::regs().UDRDR = 0x55u;
        const bool kept = S::regs().CFG1 == cfg1 && S::regs().CFG2 == cfg2 &&
                          S::regs().CRCPOLY == Regs::Crcpoly::reg.reset && S::regs().UDRDR == 0u;
        S::disable();
        // And by IOLOCK, CFG2 alone, until the reset.
        const bool locked = S::lock();
        S::regs().CFG2 = cfg2 ^ Cfg2::cpha.mask;
        const bool frozen = S::regs().CFG2 == cfg2 && (S::regs().CR1 & Cr1::iolock) != 0u;
        S::reset();
        S::regs().CFG2 = cfg2;
        const bool free = S::regs().CFG2 == cfg2 && (S::regs().CR1 & Cr1::iolock) == 0u;
        S::reset();
        // The kernel clock's selector is the RCC's, and its code reads back.
        bool selects = true;
        for (const uint8_t code : {Desk::no_kernel_code, C::template kernel_code<n>(C::kernel_default)}) {
            S::kernel_clock(code);
            selects = selects && S::kernel_clock() == code;
        }
        bench.verdict(name[n - 1u], ": every register reads its reset value after the RCC's reset", resets);
        bench.verdict(name[n - 1u], ": every bit its class has holds a one and a zero, no other bit moves", holds);
        bench.verdict(name[n - 1u], ": SPE set, the configuration does not move", kept);
        bench.verdict(name[n - 1u], ": lock() freezes CFG2 until the reset", locked && frozen && free);
        bench.verdict(name[n - 1u], ": the kernel clock's selector reads back", selects);
        S::bus_clock(false);
        bench.verdict(name[n - 1u], ": its clock gate reads as it was left", gated_on && !S::bus_clock());
    }
    template <uint8_t n>
    static void each_instance() {
        if constexpr (C::template present<n>()) {
            registers_of<n>();
        }
        if constexpr (n < 8u) {
            each_instance<static_cast<uint8_t>(n + 1u)>();
        }
    }
    static void registers() {
        quiet();
        each_instance<1>();
        quiet();
    }

    // =============================================================================
    // b - the verbs
    // =============================================================================

    static void verbs() {
        auto& bench = Desk::bench;
        quiet();

        // What each member of a configuration puts in the registers, in the
        // manual's own digits (58.11.1, 58.11.3, 58.11.4). A host selected by
        // software stands with SSI high: the select inactive.
        struct Row {
            const char* name;
            Config c;
            uint32_t cr1, cfg1, cfg2;
        };
        static constexpr Row rows[] = {
            {"the default", {}, 0x0000'1000, 0x3000'0007, 0x0440'0000},
            {"a client, not selected", {.role = SpiRole::client}, 0x0000'1000, 0x3000'0007, 0x0400'0000},
            {"a client, selected", {.role = SpiRole::client, .software_select = true}, 0, 0x3000'0007, 0x0400'0000},
            {"a client, selected high",
             {.role = SpiRole::client, .nss_active_high = true, .software_select = true}, 0x0000'1000, 0x3000'0007,
             0x1400'0000},
            {"mode 1", {.mode = SpiMode::mode1}, 0x0000'1000, 0x3000'0007, 0x0540'0000},
            {"mode 2", {.mode = SpiMode::mode2}, 0x0000'1000, 0x3000'0007, 0x0640'0000},
            {"16 bits", {.bits = Size::bits16}, 0x0000'1000, 0x3000'000F, 0x0440'0000},
            {"kernel/256", {.clock = Rate::div256}, 0x0000'1000, 0x7000'0007, 0x0440'0000},
            {"the bypass", {.clock = Rate::bypass}, 0x0000'1000, 0x8000'0007, 0x0440'0000},
            {"LSB first", {.lsb_first = true}, 0x0000'1000, 0x3000'0007, 0x04C0'0000},
            {"a client, NSS an input", {.role = SpiRole::client, .nss = SpiV5Nss::hardware_input}, 0x0000'1000,
             0x3000'0007, 0},
            {"NSS an output, 3 ahead", {.nss = SpiV5Nss::hardware_output, .select_lead = 3}, 0x0000'1000, 0x3000'0007,
             0x2040'0003},
            {"NSS a pulse, 4 between", {.nss = SpiV5Nss::hardware_pulse, .frame_gap = 4}, 0x0000'1000, 0x3000'0007,
             0x6040'0040},
            {"transmit only", {.communication = SpiV5Communication::transmit_only}, 0x0000'1000, 0x3000'0007,
             0x0442'0000},
            {"receive only", {.communication = SpiV5Communication::receive_only}, 0x0000'1000, 0x3000'0007,
             0x0444'0000},
            {"half duplex, out", {.communication = SpiV5Communication::half_duplex, .half_duplex_transmit = true},
             0x0000'1800, 0x3000'0007, 0x0446'0000},
            {"TI", {.format = SpiFrameFormat::ti}, 0x0000'1000, 0x3000'0007, 0x0448'0000},
            {"packets of 4", {.fifo_threshold = 4}, 0x0000'1000, 0x3000'0067, 0x0440'0000},
            {"DMA out", {.dma_transmit = true}, 0x0000'1000, 0x3000'8007, 0x0440'0000},
            {"DMA in", {.dma_receive = true}, 0x0000'1000, 0x3000'4007, 0x0440'0000},
            {"a checksum of 16 bits", {.crc = true, .crc_bits = 16, .crc_polynomial = 0x8005, .crc_full = false},
             0x0000'1000, 0x304F'0007, 0x0440'0000},
            {"checksums from ones", {.crc_tx_ones = true}, 0x0000'9000, 0x3000'0007, 0x0440'0000},
            {"and the other way", {.crc_rx_ones = true}, 0x0000'5000, 0x3000'0007, 0x0440'0000},
            {"the frame repeated", {.underrun = SpiV5Underrun::repeat}, 0x0000'1000, 0x3000'0207, 0x0440'0000},
            {"RDY", {.ready = true}, 0x0000'1000, 0x3000'0007, 0x0440'2000},
            {"RDY, low", {.ready = true, .ready_active_low = true}, 0x0000'1000, 0x3000'0007, 0x0440'6000},
            {"outputs kept", {.keep_outputs = true}, 0x0000'1000, 0x3000'0007, 0x8440'0000},
            {"data pads swapped", {.swap_data_pads = true}, 0x0000'1000, 0x3000'0007, 0x0440'8000},
            {"suspended when full", {.receive_suspend = true}, 0x0000'1100, 0x3000'0007, 0x0440'0000},
        };
        if constexpr (H::instance_class.sampling_delay) {
            H::reset();
            bench.verdict("sample_late is DRDS",
                          H::configure({.sample_late = true}) && H::regs().CFG1 == (0x3000'0007u | Cfg1::drds));
        }
        bool wrote = true;
        for (const Row& r : rows) {
            H::reset();
            const bool took = H::configure(r.c);
            const uint32_t cr1 = H::regs().CR1;
            const uint32_t cfg1 = H::regs().CFG1;
            const uint32_t cfg2 = H::regs().CFG2;
            if (!took || cr1 != r.cr1 || cfg1 != r.cfg1 || cfg2 != r.cfg2) {
                say(r.name, " answered ", took, ", CR1 ", hex(cr1), " for ", hex(r.cr1), ", CFG1 ", hex(cfg1), " for ",
                    hex(r.cfg1), ", CFG2 ", hex(cfg2), " for ", hex(r.cfg2));
                wrote = false;
            }
        }
        bench.verdict("configure() sets the bits the manual gives each member, and no other", wrote);

        H::reset();
        bool whole = H::configure({.role = SpiRole::client, .crc = true, .crc_polynomial = 0x1D5, .underrun_pattern = 0xA5}) &&
                     H::regs().CRCPOLY == 0x1D5u && H::regs().UDRDR == 0xA5u && H::size(0x1234) && H::size() == 0x1234u;
        H::software_select_level(false);
        whole = whole && (H::regs().CR1 & Cr1::ssi) == 0u;
        H::software_select_level(true);
        whole = whole && H::regs().CR1 == Cr1::ssi.mask;
        H::interrupts(Irq::rxp | Irq::eot | Irq::mode_fault, true);
        H::interrupts(Irq::eot, false);
        whole = whole && H::interrupts() == 0x201u;
        H::interrupts(~uint32_t{0}, true);
        whole = whole && H::interrupts() == 0x3FFu;
        H::interrupts(~uint32_t{0}, false);
        bench.verdict("the polynomial, the pattern, TSIZE, SSI and the interrupt enables read back",
                      whole && H::interrupts() == 0u);

        // What the chapter forbids is refused before a store, by configure()
        // whatever stands and by every configuring verb while SPE does.
        static constexpr Config wrong[] = {
            {.bits = static_cast<Size>(2)},
            {.fifo_threshold = 0},
            {.fifo_threshold = static_cast<uint8_t>(H::fifo_bytes / 2u + 1u)},
            {.bits = Size::bits16, .fifo_threshold = static_cast<uint8_t>(H::fifo_bytes / 4u + 1u)},
            {.crc = true, .crc_bits = 12, .crc_polynomial = 0x180F},                // no multiple of eight
            {.crc = true, .crc_bits = 8, .crc_polynomial = 0x07},                   // shorter than the frame
            {.crc = true, .crc_bits = 8, .crc_polynomial = 0x87},                   // as long as it
            {.crc = true, .crc_bits = 40, .crc_polynomial = 0x107},
            {.frame_gap = 16},
            {.nss = SpiV5Nss::hardware_output, .select_lead = 16},
            {.select_lead = 1},                                                     // SSOE alone obeys it
            {.format = SpiFrameFormat::ti, .frame_gap = 1},
            {.nss = SpiV5Nss::hardware_pulse, .frame_gap = 1},
            {.bits = Size::bits7, .ready = true},
            {.role = SpiRole::client, .keep_outputs = true},
            {.role = SpiRole::client, .nss = SpiV5Nss::hardware_output},
            {.role = SpiRole::client, .receive_suspend = true},
        };
        const uint32_t held1 = H::regs().CFG1;
        const uint32_t held2 = H::regs().CFG2;
        bool refused = true;
        for (const Config& c : wrong) {
            if (H::configure(c) || H::regs().CFG1 != held1 || H::regs().CFG2 != held2) {
                say("taken: the configuration number ", static_cast<uint32_t>(&c - wrong));
                refused = false;
            }
        }
        if constexpr (H::max_bits < 32u) {
            refused = !H::configure({.bits = Size::bits17}) &&
                      !H::configure({.crc = true, .crc_bits = 24, .crc_polynomial = 0x107}) && refused;
        }
        if constexpr (!H::instance_class.sampling_delay) {
            refused = !H::configure({.sample_late = true}) && refused;
        }
        bench.verdict("configure() refuses what the chapter forbids, and writes nothing", refused);
        bench.verdict("size() refuses 65535 frames under the checksum, and takes them without",
                      !H::size(0xFFFF) && H::size() == 0x1234u && H::configure({}) && H::size(0xFFFF));
        (void)H::size(7);
        (void)H::enable();
        const bool shut = H::enabled() && !H::configure({.mode = SpiMode::mode3}) && !H::size(9) && !H::lock() &&
                          H::regs().CFG2 == 0x0440'0000u && H::size() == 7u && (H::regs().CR1 & Cr1::iolock) == 0u;
        H::disable();
        bench.verdict("with SPE set configure(), size() and lock() refuse, and nothing moves", shut && !H::enabled());
        quiet();
    }

    // =============================================================================
    // c - frames
    // =============================================================================

    static void frames() {
        auto& bench = Desk::bench;
        quiet();
        for (uint8_t m = 0; m < 4u; ++m) {
            for (const bool lsb : {false, true}) {
                bool ok = true;
                for (const uint8_t bits : {4, 5, 7, 8, 9, 12, 15, 16, 17, 23, 24, 25, 31, 32}) {
                    if (bits > H::max_bits) {
                        continue;
                    }
                    Config c = calling(Desk::fastest, size_of(bits), modes[m]);
                    c.lsb_first = lsb;
                    const uint8_t n = depth(c.bits);
                    const Burst b = burst(c, n);
                    ok = ok && exact(b, c.bits, n);
                    done();
                }
                bench.verdict(mode_name[m],
                              lsb ? ", LSB first: a full FIFO of every width, both ways, exact"
                                  : ", MSB first: a full FIFO of every width, both ways, exact",
                              ok);
            }
        }

        // The bit order is the wire's: each end alone turned round reads the
        // other's frames backwards.
        Config lsb = answering(calling());
        lsb.lsb_first = true;
        const Burst turned = burst(calling(), lsb, 1);
        done();
        const auto backwards = [](uint32_t v) {
            uint32_t r = 0;
            for (uint8_t k = 0; k < 8u; ++k) {
                r |= ((v >> k) & 1u) << (7u - k);
            }
            return r;
        };
        bench.verdict("one end LSB first and the other not: every bit in the opposite place",
                      turned.ran && turned.at_client[0] == backwards(word(End::host, 0, Size::bits8)) &&
                          turned.at_host[0] == backwards(word(End::client, 0, Size::bits8)));

        // 58.4.9: a wider access carries several frames, the first in its low
        // bits. Eight bytes as two words or four half-words, four half-words
        // as two words.
        const auto packed = [](Size d, uint8_t bytes) {
            const uint8_t each = access(d);
            const uint8_t together = static_cast<uint8_t>(bytes / each);
            const uint8_t n = static_cast<uint8_t>(8u / each);
            Config c = calling(Desk::fastest, d);
            c.fifo_threshold = together;   // RXP when a whole access stands ready
            Burst b;
            if (!stage(c, answering(c), n)) {
                return false;
            }
            (void)H::enable();
            for (uint8_t i = 0; i < n; i = static_cast<uint8_t>(i + together)) {
                uint32_t at_host = 0;
                uint32_t at_client = 0;
                for (uint8_t k = 0; k < together; ++k) {
                    at_host |= word(End::host, i + k, d) << (8u * each * k);
                    at_client |= word(End::client, i + k, d) << (8u * each * k);
                }
                if (bytes == 4u) {
                    P::write32(at_client);
                    H::write32(at_host);
                } else {
                    P::write16(static_cast<uint16_t>(at_client));
                    H::write16(static_cast<uint16_t>(at_host));
                }
            }
            go(b, c, n);
            for (uint8_t i = 0; i < n; i = static_cast<uint8_t>(i + together)) {
                const uint32_t in_host = (H::status() & Sr::rxp) == 0u ? 0u : bytes == 4u ? H::read32() : H::read16();
                const uint32_t in_client = (P::status() & Sr::rxp) == 0u ? 0u : bytes == 4u ? P::read32() : P::read16();
                for (uint8_t k = 0; k < together; ++k) {
                    b.at_host[i + k] = (in_host >> (8u * each * k)) & mask(d);
                    b.at_client[i + k] = (in_client >> (8u * each * k)) & mask(d);
                }
            }
            b.heard = b.answered = n;
            const bool ok = exact(b, d, n);
            done();
            return ok;
        };
        bench.verdict("bytes packed four to an access, written and read in order", packed(Size::bits8, 4));
        bench.verdict("bytes packed two to an access", packed(Size::bits8, 2));
        bench.verdict("half-words packed two to an access", packed(Size::bits16, 4));
        quiet();
    }

    // =============================================================================
    // d - the rates
    // =============================================================================
    // The time between two runs of different lengths is that many bits of the
    // wire: the run's start, some five SCK periods of the block's own, and the
    // core's cost of a start and of an end are in both and cancel. What is left
    // is the turn of the loop that reads each end, and the kernel clock's
    // error.

    static uint32_t spent(const Config& c, uint8_t n) {
        const Burst b = burst(c, n);
        done();
        return b.ran ? b.cycles : 0u;
    }
    static void judge(const char* name, const char* what, uint32_t longer, uint32_t shorter, uint64_t kernel_cycles) {
        const uint32_t due = core_cycles(kernel_cycles);
        const uint32_t slack = 2u * turn() + due / 1000u * Desk::kernel_permille + 1u;
        const uint32_t took = longer - shorter;
        const bool ok = shorter != 0u && longer > shorter && took + slack >= due && took <= due + slack;
        if (!ok) {
            say(what, ": ", took, " cycles for ", due, ", give or take ", slack);
        }
        Desk::bench.verdict(name, what, ok);
    }
    static void rates() {
        quiet();
        const uint8_t n = depth(Size::bits8);
        for (uint8_t code = static_cast<uint8_t>(Desk::fastest); code < 8u; ++code) {
            const Rate r = static_cast<Rate>(code);
            const Config c = calling(r);
            const uint32_t shorter = spent(c, 2);
            judge(rate_name[code], ": a frame of 8 bits lasts eight divisions of the kernel clock", spent(c, n), shorter,
                  static_cast<uint64_t>(n - 2u) * 8u * spi_division(r));
        }
        // MIDI: so many SCK periods between two frames, none after the last.
        Config c = calling(Rate::div64);
        const uint32_t close = spent(c, n);
        c.frame_gap = 15;
        judge("MIDI = 15", ": fifteen SCK periods between two frames", spent(c, n), close, (n - 1u) * 15ull * 64u);
        // MSSI: so many more from the select to the first edge.
        c = calling(Rate::div256);
        c.nss = SpiV5Nss::hardware_output;
        const uint32_t at_once = spent(c, 2);
        c.select_lead = 15;
        judge("MSSI = 15", ": fifteen SCK periods more before the first frame", spent(c, 2), at_once, 15ull * 256u);
        say("one turn of the polling loop: ", turn(), " cycles");
        quiet();
    }

    // =============================================================================
    // e - the select
    // =============================================================================

    /// A burst whose client is selected by its NSS pad, the host's select a
    /// plain output: put active after the client's enable, before it, or
    /// never. The host's MISO is pulled up, so a client that lets go of its
    /// line reads as ones.
    enum class When : uint8_t { after, before, never };
    static Burst by_pad(bool active, When when, uint8_t n) {
        const Config c = calling();
        Config k = answering(c);
        k.nss = SpiV5Nss::hardware_input;
        k.nss_active_high = active;
        Burst b;
        HostNss::output(when == When::before ? active : !active);
        ClientNss::function(Desk::client_pins.nss.function);
        settle();
        if (!stage(c, k, n)) {
            return b;
        }
        HostMiso::function(Desk::host_pins.miso.function, {.pull = C::PinPull::up});
        load<P>(End::client, c.bits, n);
        (void)H::enable();
        load<H>(End::host, c.bits, n);
        if (when != When::never) {
            HostNss::output(active);
        }
        settle();
        go(b, c, n);
        b.answered = unload<H>(c.bits, b.at_host);
        b.heard = unload<P>(c.bits, b.at_client);
        HostNss::output(!active);
        done();
        return b;
    }
    static bool deaf(const Burst& b, uint8_t n) {
        bool ones = b.ran && b.answered == n && b.heard == 0u && (b.client_flags & (Sr::eot | Sr::rxp | Sr::udr)) == 0u;
        for (uint8_t i = 0; i < n; ++i) {
            ones = ones && b.at_host[i] == 0xFFu;
        }
        return ones;
    }

    static void select() {
        auto& bench = Desk::bench;
        quiet();
        for (const bool active : {false, true}) {
            const char* const level = active ? "NSS active high: " : "NSS active low: ";
            bench.verdict(level, "a selected client exchanges, exact", exact(by_pad(active, When::after, 4), Size::bits8, 4));
            bench.verdict(level, "one not selected hears nothing and lets go of its line",
                          deaf(by_pad(active, When::never, 4), 4));
            bench.verdict(level, "one enabled under an active select waits for an edge of it",
                          deaf(by_pad(active, When::before, 4), 4));
        }
        HostNss::release();
        ClientNss::release();
        {
            const Config c = calling();
            Config k = answering(c);
            k.software_select = false;
            Burst b;
            const bool staged = stage(c, k, 3);
            HostMiso::function(Desk::host_pins.miso.function, {.pull = C::PinPull::up});
            load<P>(End::client, c.bits, 3);
            (void)H::enable();
            load<H>(End::host, c.bits, 3);
            settle();
            go(b, c, 3);
            b.answered = unload<H>(c.bits, b.at_host);
            b.heard = unload<P>(c.bits, b.at_client);
            H::disable();
            // The same client selected by SSI while it runs.
            P::software_select_level(false);
            const bool again = H::size(3) && H::enable();
            load<H>(End::host, c.bits, 3);
            Burst s;
            go(s, c, 3);
            s.answered = unload<H>(c.bits, s.at_host);
            s.heard = unload<P>(c.bits, s.at_client);
            done();
            bench.verdict("SSI inactive: the client is deaf, and hears once the level is moved",
                          staged && deaf(b, 3) && again && exact(s, c.bits, 3));
        }

        // The mode fault (58.5.2): a host whose select input is active. The
        // client's end of the wire gives the level, a plain output: a pad's
        // pull would lose it to any resistor on the wire.
        H::reset();
        P::reset();
        ClientNss::output(true);
        HostNss::function(Desk::host_pins.nss.function);
        settle();
        bool ok = H::configure({.nss = SpiV5Nss::hardware_input}) && H::enable();
        settle();
        const bool calm = H::enabled() && (H::status() & Sr::modf) == 0u;
        ClientNss::output(false);
        settle();
        const bool fault = (H::status() & Sr::modf) != 0u && !H::enabled() && (H::regs().CFG2 & Cfg2::master) == 0u;
        const bool barred = !H::enable() && !H::enabled();
        ClientNss::output(true);
        settle();
        H::clear(Flag::mode_fault);
        const bool mended = (H::status() & Sr::modf) == 0u && H::enable() && H::enabled();
        H::disable();
        bench.verdict("a host's select input pulled active: MODF, SPE and MASTER down", ok && calm && fault);
        bench.verdict("enable() refuses while MODF stands, and serves once it is cleared", barred && mended);
        HostNss::release();
        ClientNss::release();
        H::reset();

        // The select as the host's own output, at both polarities: inactive
        // until CSTART, active under the frames, inactive after EOT, and the
        // client's pad obeys it.
        const auto output = [](SpiV5Nss kind, bool active, uint8_t n, uint8_t& windows) {
            Config c = calling(Rate::div256);
            c.nss = kind;
            c.nss_active_high = active;
            c.frame_gap = kind == SpiV5Nss::hardware_pulse ? 15 : 0;
            Config k = answering(c);
            k.nss = SpiV5Nss::hardware_input;
            k.nss_active_high = active;
            ClientNss::function(Desk::client_pins.nss.function,
                                {.pull = active ? C::PinPull::down : C::PinPull::up});
            settle();
            if (!stage(c, k, n)) {
                return false;
            }
            HostNss::function(Desk::host_pins.nss.function, {.speed = Desk::host_pins.speed});
            load<P>(End::client, c.bits, n);
            (void)H::enable();
            load<H>(End::host, c.bits, n);
            settle();
            const bool before = HostNss::read() == !active;
            // SCK rests for fifteen periods between two frames, and the pulse
            // is fourteen of them: 3584 kernel cycles, many turns of any loop.
            windows = 0;
            bool level = !active;
            Burst b;
            const uint32_t limit = patience(5u * n, c.bits, c.clock);   // measured before the clock runs
            H::start();
            b.ran = wait(
                [&] {
                    const bool now = HostNss::read();
                    windows = static_cast<uint8_t>(windows + (now != level && now == active));
                    level = now;
                    return (H::status() & Sr::eot) != 0u;
                },
                limit);
            b.ran = at_rest(c) && b.ran;
            settle();
            const bool after = HostNss::read() == !active;
            b.host_flags = H::status();
            b.client_flags = P::status();
            b.answered = unload<H>(c.bits, b.at_host);
            b.heard = unload<P>(c.bits, b.at_client);
            done();
            HostNss::release();
            ClientNss::release();
            return before && after && exact(b, c.bits, n);
        };
        for (const bool active : {false, true}) {
            uint8_t whole = 0;
            uint8_t cut = 0;
            const bool one = output(SpiV5Nss::hardware_output, active, 4, whole);
            const bool each = output(SpiV5Nss::hardware_pulse, active, 4, cut);
            const char* const level = active ? "NSS driven, active high: " : "NSS driven, active low: ";
            bench.verdict(level, "one window around four frames, exact", one && whole == 1u);
            bench.verdict(level, "SSOM: a window for each of the four, exact", each && cut == 4u);
        }
        quiet();
    }

    // =============================================================================
    // f - the checksum
    // =============================================================================

    /// The checksum of 58.5.3 for one more frame, `degree` bits wide, the
    /// polynomial without its top bit.
    static uint32_t crc_of(uint32_t crc, uint32_t frame, uint8_t bits, uint8_t degree, uint32_t polynomial) {
        const uint32_t all = degree == 32u ? ~uint32_t{0} : (uint32_t{1} << degree) - 1u;
        for (uint8_t k = bits; k != 0u; --k) {
            const bool in = ((frame >> (k - 1u)) & 1u) != 0u;
            const bool out = ((crc >> (degree - 1u)) & 1u) != 0u;
            crc = ((crc << 1) ^ (in != out ? polynomial : 0u)) & all;
        }
        return crc;
    }
    struct Sum {
        uint8_t bits;
        uint8_t length;        ///< CRCSIZE and the polynomial's degree
        uint32_t polynomial;   ///< without its top bit
        bool ones;
    };
    static constexpr std::array<Sum, 9> sums{{{8, 8, 0x07, false},
                                              {8, 8, 0xD5, true},
                                              {4, 8, 0x07, false},
                                              {8, 16, 0x1021, true},
                                              {12, 12, 0x80F, false},
                                              {16, 16, 0x8005, false},
                                              {8, 24, 0x86'4CFB, false},
                                              {16, 32, 0x04C1'1DB7, true},
                                              {32, 32, 0x04C1'1DB7, false}}};
    /// CRCPOLY holds the polynomial with its top bit, or, where that bit is one
    /// past the class's most, without it and CRC33_17 stands for it.
    static Config summed(const Sum& s) {
        Config c = calling(Desk::fastest, size_of(s.bits));
        c.crc = true;
        c.crc_bits = s.length;
        c.crc_full = s.length == H::max_bits;
        c.crc_polynomial = c.crc_full ? s.polynomial : s.polynomial | uint32_t{1} << s.length;
        c.crc_tx_ones = c.crc_rx_ones = s.ones;
        return c;
    }
    static void checksum() {
        auto& bench = Desk::bench;
        quiet();
        for (const Sum& s : sums) {
            if (s.bits > H::max_bits || s.length > H::max_bits) {
                continue;
            }
            const Config c = summed(s);
            const uint8_t n = std::min<uint8_t>(depth(c.bits), 5);
            const Burst b = burst(c, n);
            uint32_t from_host = s.ones ? (s.length == 32u ? ~uint32_t{0} : (uint32_t{1} << s.length) - 1u) : 0u;
            uint32_t from_client = from_host;
            for (uint8_t i = 0; i < n; ++i) {
                from_host = crc_of(from_host, word(End::host, i, c.bits), s.bits, s.length, s.polynomial);
                from_client = crc_of(from_client, word(End::client, i, c.bits), s.bits, s.length, s.polynomial);
            }
            const bool sums_right = H::tx_crc() == from_host && P::rx_crc() == from_host &&
                                    P::tx_crc() == from_client && H::rx_crc() == from_client;
            if (!sums_right) {
                say("TXCRC ", hex(H::tx_crc()), " for ", hex(from_host), ", RXCRC ", hex(H::rx_crc()), " for ",
                    hex(from_client));
            }
            done();
            print(typename Desk::Console{}, "    ", s.length, " bits after frames of ", s.bits, crlf);
            bench.verdict("the checksum both ways is the polynomial's, and no part of the data",
                          exact(b, c.bits, n) && sums_right);
        }

        // Each end judges the other's: one that sends from another start is
        // told by its far end alone.
        const Config c = summed(sums[0]);
        for (const bool client_wrong : {true, false}) {
            Config host = c;
            Config client = answering(c);
            (client_wrong ? client : host).crc_tx_ones = true;
            const Burst b = burst(host, client, 3);
            const bool host_told = (b.host_flags & Sr::crce) != 0u;
            const bool client_told = (b.client_flags & Sr::crce) != 0u;
            H::clear(Flag::crc_error);
            P::clear(Flag::crc_error);
            const bool cleared = ((H::status() | P::status()) & Sr::crce) == 0u;
            done();
            bench.verdict(client_wrong ? "a wrong checksum from the client: CRCE at the host alone"
                                       : "a wrong checksum from the host: CRCE at the client alone",
                          b.ran && b.answered == 3u && b.heard == 3u && host_told == client_wrong &&
                              client_told == !client_wrong && cleared);
        }
        // Whatever the order of a checksum's bits under LSBFRST, the two ends
        // agree on it.
        Config lsb = summed(sums[3]);
        lsb.lsb_first = true;
        const Burst b = burst(lsb, 4);
        done();
        bench.verdict("LSB first: both ends still agree on the checksum", exact(b, lsb.bits, 4));
        quiet();
    }

    // =============================================================================
    // g - the TI protocol
    // =============================================================================

    static void ti() {
        auto& bench = Desk::bench;
        quiet();
        const auto wire_select = [] {
            HostNss::function(Desk::host_pins.nss.function, {.speed = Desk::host_pins.speed});
            ClientNss::function(Desk::client_pins.nss.function);
        };
        const auto talking = [](Rate r, Size d) {
            Config c = calling(r, d);
            c.format = SpiFrameFormat::ti;
            return c;
        };
        for (uint8_t code = static_cast<uint8_t>(Desk::fastest); code < 8u; code = static_cast<uint8_t>(code + 2u)) {
            bool ok = true;
            for (const uint8_t bits : {4, 8, 13, 16, 32}) {
                if (bits > H::max_bits) {
                    continue;
                }
                const Config c = talking(static_cast<Rate>(code), size_of(bits));
                H::disable();
                P::disable();
                (void)H::configure(c);
                wire_select();
                const uint8_t n = std::min<uint8_t>(depth(c.bits), 5);
                ok = ok && exact(burst(c, n), c.bits, n);
                done();
            }
            bench.verdict(rate_name[code], ": frames of every width under NSS pulses, exact", ok);
        }
        // A pulse where the client has a frame half taken: the host's frames
        // are half as long as the client's.
        const Config c = talking(Rate::div64, Size::bits8);
        Config k = answering(c);
        k.bits = Size::bits16;
        const Burst b = burst(c, k, 4);
        const bool told = (b.client_flags & Sr::tifre) != 0u;
        P::clear(Flag::ti_frame_error);
        bench.verdict("a pulse inside a frame: TIFRE, cleared through IFCR",
                      b.ran && told && (P::status() & Sr::tifre) == 0u);
        done();
        quiet();
    }

    // =============================================================================
    // h - the overrun, and the ends of a run
    // =============================================================================

    /// A run longer than the FIFOs, this context both ends of it: the host is
    /// fed a frame when the client has its answer to it in, and room for it
    /// (`deaf`: whether or not). `answers` false: a client with nothing to say.
    struct Long {
        bool ran = false;
        uint16_t heard = 0;
        bool exact = true;
    };
    static Long carry(const Config& c, const Config& k, uint16_t n, bool deaf = false, bool answers = true) {
        Long r;
        if (!stage(c, k, n)) {
            return r;
        }
        const uint8_t room = depth(c.bits);
        (void)H::enable();
        uint16_t said = 0;
        uint16_t sent = 0;
        uint16_t back = 0;
        const auto step = [&] {
            const uint32_t host = H::status();
            const uint32_t client = P::status();
            if (answers && said < n && (client & Sr::txp) != 0u) {
                put<P>(k.bits, word(End::client, said++, k.bits));
            }
            if (sent < n && (host & Sr::txp) != 0u && (!answers || sent < said) &&
                (deaf || sent - r.heard < room) && sent - back < room) {
                put<H>(c.bits, word(End::host, sent++, c.bits));
            }
            if ((host & Sr::rxp) != 0u) {
                const uint32_t v = get<H>(c.bits);
                r.exact = r.exact && (!answers || v == word(End::client, back, c.bits));
                ++back;
            }
            if (!deaf && (client & Sr::rxp) != 0u) {
                r.exact = get<P>(k.bits) == word(End::host, r.heard, k.bits) && r.exact;
                ++r.heard;
            }
            return back == n && (deaf || r.heard == n);
        };
        H::start();
        r.ran = wait(step, patience(n, c.bits, c.clock) + 40u * n * turn()) && at_rest(c);
        return r;
    }

    static void overrun() {
        auto& bench = Desk::bench;
        quiet();
        for (const Size d : {Size::bits8, Size::bits16, widest}) {
            const Config c = calling(Desk::fastest, d);
            Config k = answering(c);
            k.communication = SpiV5Communication::receive_only;
            const uint8_t full = depth(d);
            const Long l = carry(c, k, static_cast<uint16_t>(full + 3u), true, false);
            const bool rose = (P::status() & Sr::ovr) != 0u;
            Frames first{};
            const uint8_t held = unload<P>(d, first);
            const bool stands = (P::status() & Sr::ovr) != 0u;   // reading does not clear it
            P::clear(Flag::overrun);
            const bool cleared = (P::status() & Sr::ovr) == 0u;
            done();
            print(typename Desk::Console{}, "    frames of ", width(d), " bits", crlf);
            bench.verdict("three frames past a full receive FIFO: OVR, and the first ones kept",
                          l.ran && rose && right("the client's", End::host, d, first, held, full));
            bench.verdict("OVR stands until it is cleared", stands && cleared);
        }
        {
            const Config c = calling();
            const Long l = carry(c, answering(c), 100);
            const bool clean = ((H::status() | P::status()) & Flag::errors) == 0u;
            done();
            bench.verdict("a hundred frames fed as they go, both ways, exact", l.ran && l.exact && clean);
        }

        // finish() is the way out of a run (58.4.13): it waits for the wire,
        // empties the FIFO and clears SPE; on a short budget it says so. In
        // mode 1 the last edge is behind the flag it waits for.
        for (const Size d : {Size::bits8, Size::bits16}) {
            const Config c = calling(Rate::div256, d, SpiMode::mode1);
            bool ok = stage(c, answering(c), 3);
            load<P>(End::client, d, 3);
            (void)H::enable();
            load<H>(End::host, d, 3);
            H::start();
            ok = H::finish(patience(3, d, c.clock)) && ok;
            Frames in{};
            const uint8_t heard = unload<P>(d, in);
            ok = ok && !H::enabled() && right("the client's", End::host, d, in, heard, 3);
            P::disable();
            bench.verdict(d == Size::bits8 ? "finish(): three bytes out, then SPE down"
                                           : "finish(): three half-words out, then SPE down",
                          ok);
        }
        {
            const Config c = calling(Rate::div256);
            const bool ok = stage(c, answering(c), 3);
            (void)H::enable();
            load<H>(End::host, c.bits, 3);
            H::start();
            const bool ended = H::finish(2);
            bench.verdict("finish() out of its budget says so, SPE down all the same", ok && !ended && !H::enabled());
            done();
        }

        // suspend(): the frame on the wire is the last. The run begins some
        // five SCK periods after CSTART and a frame is eight: seventeen
        // periods on, the second is half way.
        const Config c = calling(Rate::div256);
        bool ok = stage(c, answering(c), 0);
        load<P>(End::client, c.bits, 6);
        (void)H::enable();
        load<H>(End::host, c.bits, 6);
        H::start();
        pause(core_cycles(17u * 256u));
        const bool running = H::started() && (H::status() & Sr::susp) == 0u;
        H::suspend();
        const bool suspended = until<H>(Sr::susp, patience(2, c.bits, c.clock));
        const bool stopped = !H::started();
        pause(core_cycles(20u * 256u));
        Frames in{};
        const uint8_t heard = unload<P>(c.bits, in);
        ok = ok && running && suspended && stopped && right("the client's", End::host, c.bits, in, heard, 2);
        H::clear(Flag::suspended);
        ok = ok && (H::status() & Sr::susp) == 0u;
        done();
        bench.verdict("suspend(): the second frame ends, SUSP rises, CSTART falls, and no third is clocked", ok);
        quiet();
    }

    // =============================================================================
    // i - DMA, both ends
    // =============================================================================
    // The requests are the block's (58.4.14): a series of beats for a packet,
    // and at the run's end what is left. The engines are the desk's, driven by
    // their own verbs, so what is judged is the block's half.

    template <typename T>
    static bool blocks(const Config& c, std::span<const T> host_out, std::span<T> host_in,
                       std::span<const T> client_out, std::span<T> client_in, uint16_t n) {
        using HostTx = typename Desk::HostTx;
        using HostRx = typename Desk::HostRx;
        using ClientTx = typename Desk::ClientTx;
        using ClientRx = typename Desk::ClientRx;
        by_hand_ = true;
        host_flags_ = 0;
        client_flags_ = 0;
        (void)H::finish(1);
        (void)P::finish(1);
        bool ok = H::configure(c) && H::size(n) && P::configure(answering(c)) && P::size(n);
        wires();
        C::template arm_engine<HostRx>(H::rx_address(), H::dma_rx_request(), C::dma_level_loses, C::dma_irq_end);
        C::template arm_engine<HostTx>(H::tx_address(), H::dma_tx_request(), C::dma_level_waits, C::dma_irq_end);
        C::template arm_engine<ClientRx>(P::rx_address(), P::dma_rx_request(), C::dma_level_loses, C::dma_irq_end);
        C::template arm_engine<ClientTx>(P::tx_address(), P::dma_tx_request(), C::dma_level_waits, C::dma_irq_end);
        ok = ClientRx::start(client_in) && ClientTx::start(client_out) && ok;
        P::clear(Flag::clearable);
        (void)P::enable();
        // The client's first answers are in before the clock runs: all of them,
        // or no room for another packet.
        ok = wait([] { return (P::status() & (Sr::txtf | Sr::txp)) != Sr::txp.mask; }, us(200)) && ok;
        ok = HostRx::start(host_in) && HostTx::start(host_out) && ok;
        H::clear(Flag::clearable);
        (void)H::enable();
        H::start();
        const uint32_t limit = patience(n, c.bits, c.clock);
        ok = wait([] { return ((host_flags_ & client_flags_) & HostRx::flag_complete) != 0u; }, limit) && ok;
        ok = until<H>(Sr::eot, limit) && until<P>(Sr::eot, limit) && at_rest(c) && ok;
        ok = ((host_flags_ | client_flags_) & HostRx::flag_error) == 0u && ok;
        ok = ((H::status() | P::status()) & Flag::errors) == 0u && ok;
        HostRx::stop();
        HostTx::stop();
        ClientRx::stop();
        ClientTx::stop();
        by_hand_ = false;
        done();
        return ok;
    }
    /// `n` frames of T each way, `together` of them to a beat where T is wider
    /// than a frame.
    template <typename T>
    static bool on_engines(Config c, uint16_t n) {
        static std::array<T, 64> out_h, in_h, out_c, in_c;
        const uint8_t together = static_cast<uint8_t>(sizeof(T) / access(c.bits));
        const uint16_t beats = static_cast<uint16_t>(n / together);
        in_h.fill(0);
        in_c.fill(0);
        const auto beat = [&](End e, uint16_t i) {
            uint32_t v = 0;
            for (uint8_t k = 0; k < together; ++k) {
                v |= word(e, static_cast<uint32_t>(i) * together + k, c.bits) << (8u * access(c.bits) * k);
            }
            return static_cast<T>(v);
        };
        for (uint16_t i = 0; i < beats; ++i) {
            out_h[i] = beat(End::host, i);
            out_c[i] = beat(End::client, i);
        }
        c.dma_transmit = c.dma_receive = true;
        c.fifo_threshold = together;
        bool ok = blocks<T>(c, {out_h.data(), beats}, {in_h.data(), beats}, {out_c.data(), beats}, {in_c.data(), beats}, n);
        for (uint16_t i = 0; ok && i < beats; ++i) {
            ok = in_c[i] == out_h[i] && in_h[i] == out_c[i];
            if (!ok) {
                say("beat ", i, ": ", hex(static_cast<uint32_t>(in_c[i])), " for ", hex(static_cast<uint32_t>(out_h[i])),
                    " and ", hex(static_cast<uint32_t>(in_h[i])), " for ", hex(static_cast<uint32_t>(out_c[i])));
            }
        }
        return ok;
    }

    static void dma() {
        auto& bench = Desk::bench;
        if constexpr (!engines) {
            bench.skip_rest("this desk names no DMA engines");
        } else {
            quiet();
            for (uint8_t code = static_cast<uint8_t>(Desk::fastest); code < 8u; code = static_cast<uint8_t>(code + 2u)) {
                const Rate r = static_cast<Rate>(code);
                bool ok = on_engines<uint8_t>(calling(r), 61) && on_engines<uint16_t>(calling(r, Size::bits16), 33);
                if constexpr (H::max_bits == 32u) {
                    ok = ok && on_engines<uint32_t>(calling(r, Size::bits32), 17);
                }
                bench.verdict(rate_name[code], ": every frame width, both ends on the engines, exact", ok);
            }
            bench.verdict("bytes two to a beat", on_engines<uint16_t>(calling(), 40));
            if constexpr (H::fifo_bytes >= 8u) {
                bench.verdict("bytes four to a beat", on_engines<uint32_t>(calling(), 40));
                bench.verdict("half-words two to a beat", on_engines<uint32_t>(calling(Desk::fastest, Size::bits16), 20));
            }
            Config c = summed(sums[0]);
            bench.verdict("the checksum goes by itself, after the engines' last beat and into neither buffer",
                          on_engines<uint8_t>(c, 21));
            quiet();
        }
    }

    // =============================================================================
    // j - the host task
    // =============================================================================
    // SpiHost's requests against a client that lives in its own interrupt, its
    // FIFO full of answers, and keeps what it hears with the D/C line's level.

    static constexpr uint16_t longest = 120;
    struct Ear {
        volatile bool live = false;
        volatile uint16_t heard = 0;
        uint16_t sent = 0;
        uint16_t due = 0;
        std::array<uint32_t, longest> frame{};
        std::array<bool, longest> dc{};

        void take(uint32_t v, bool dc_high) {
            const uint16_t at = heard;
            if (at < longest) {
                frame[at] = v;
                dc[at] = dc_high;
            }
            heard = static_cast<uint16_t>(at + 1u);
        }
    };
    static bool listen(SpiMode mode, Size d, uint16_t frames_due, bool lsb_first = false) {
        ear_ = {};
        bool ok = Client::init(Desk::clock, {.mode = mode, .bits = d, .lsb_first = lsb_first, .nss_pull = false});
        ok = Client::arm(0) && ok;
        ear_.due = frames_due;
        while (ear_.sent < frames_due && Client::writable()) {
            Client::write(word(End::client, ear_.sent, d));
            ear_.sent = static_cast<uint16_t>(ear_.sent + 1u);
        }
        ear_.live = true;
        P::interrupts(Irq::rxp, true);
        C::Interrupts::enable(P::irq());
        return ok;
    }
    static void deafen() {
        C::Interrupts::disable(P::irq());
        ear_.live = false;
    }

    // ---- a request's buffers: a frame takes one byte, two or four, the low one first -----

    template <size_t N>
    static void store(std::array<uint8_t, N>& b, uint32_t i, Size d, uint32_t v) {
        for (uint8_t k = 0; k < access(d); ++k) {
            b[i * access(d) + k] = static_cast<uint8_t>(v >> (8u * k));
        }
    }
    template <size_t N>
    static uint32_t fetch(const std::array<uint8_t, N>& b, uint32_t i, Size d) {
        uint32_t v = 0;
        for (uint8_t k = 0; k < access(d); ++k) {
            v |= static_cast<uint32_t>(b[i * access(d) + k]) << (8u * k);
        }
        return v;
    }

    struct Shape {
        const char* name;
        uint8_t cmd;   ///< command frames ahead of the data
        bool out;      ///< the data goes out (all-ones when not)
        bool in;       ///< the answers are kept (discarded when not)
        bool data;     ///< there is a data phase
    };
    static constexpr std::array<Shape, 7> shapes{{{"a write and a read at once", 0, true, true, true},
                                                  {"a write", 0, true, false, true},
                                                  {"a read", 0, false, true, true},
                                                  {"neither buffer", 0, false, false, true},
                                                  {"a command, then a read", 3, false, true, true},
                                                  {"a command, then a write", 2, true, false, true},
                                                  {"a command alone", 3, false, false, false}}};

    alignas(4) static inline std::array<uint8_t, 4u * longest> command_{};
    alignas(4) static inline std::array<uint8_t, 4u * longest> out_{};
    alignas(4) static inline std::array<uint8_t, 4u * longest + 4u> in_{};

    template <typename Task>
    static typename Task::Request request(const Shape& s, SpiMode mode, Size d, uint16_t len, Rate clock,
                                          SpiEngine engine) {
        // The bits above a short frame are ones going out: they must not leave.
        const uint32_t above = ~mask(d);
        for (uint16_t i = 0; i < s.cmd; ++i) {
            store(command_, i, d, word(End::host, i, d) | above);
        }
        for (uint16_t i = 0; i < len; ++i) {
            store(out_, i, d, word(End::host, s.cmd + i, d) | above);
        }
        in_.fill(0xEE);
        typename Task::Request r{};
        r.cs = HostNss::ref();
        r.dc = DcPad::ref();
        r.cmd = lend<Lease::reply>(static_cast<const uint8_t*>(command_.data()));
        r.tx = lend<Lease::reply>(s.out ? static_cast<const uint8_t*>(out_.data()) : nullptr);
        r.rx = lend<Lease::reply>(s.in ? in_.data() : nullptr);
        r.len = s.data ? len : uint16_t{0};
        r.cmd_len = s.cmd;
        r.clock = clock;
        r.mode = mode;
        r.bits = d;
        r.engine = engine;
        return r;
    }
    static bool lines_high() { return HostNss::read() && DcPad::read(); }

    /// One request, whole: the answer of start(), both ends' frames, the D/C
    /// under each, three wires at rest when it ends and none of the block's
    /// interrupts left up. The D/C stands at the wrong level when it starts.
    template <typename Task>
    static bool transact(const Shape& s, SpiMode mode, Size d, uint16_t len, Rate clock, SpiEngine engine) {
        const typename Task::Request r = request<Task>(s, mode, d, len, clock, engine);
        const uint16_t frames_due = static_cast<uint16_t>(r.cmd_len + r.len);
        // The clock at the mode's level before a client listens: prime()'s use.
        Task::prime(mode, clock, d);
        if (!listen(mode, d, frames_due, Task::lsb_first())) {
            return false;
        }
        if (s.cmd != 0u) {
            DcPad::set();
        } else {
            DcPad::clear();
        }
        ends_ = 0;
        const SpiStart answer = Task::start(r);
        const uint32_t limit = patience(frames_due, d, clock);
        const bool over = answer.ended ? engine == SpiEngine::polled && answer.status == spi_ok
                                       : wait([] { return ends_ != 0u; }, limit);
        const bool rested = lines_high() && HostSck::read() == spi_cpol(mode);
        const bool silent = H::interrupts() == 0u;
        const bool all = wait([&] { return ear_.heard >= frames_due; }, limit) && ear_.heard == frames_due;
        const uint32_t wrong = P::status() & Flag::errors;
        deafen();
        bool ok = over && Task::status() == spi_ok && rested && silent && all && wrong == 0u;
        if (!ok) {
            say(s.name, ", ", len, " of ", width(d), " bits: over ", over, ", status ", Task::status(), ", wires at rest ",
                rested, ", heard ", static_cast<uint16_t>(ear_.heard), " of ", frames_due, ", client SR ", hex(wrong));
        }
        for (uint16_t i = 0; ok && i < frames_due; ++i) {
            const bool command = i < s.cmd;
            const uint32_t due = command || s.out ? word(End::host, i, d) : mask(d);
            ok = ear_.frame[i] == due;
            if (!ok) {
                differs("the client's", i, d, ear_.frame[i], due);
            }
            // The last command frame is heard as the line is about to rise.
            if (ok && i + 1u != s.cmd && ear_.dc[i] == command) {
                say("the D/C line under frame ", i);
                ok = false;
            }
            if (ok && !command && s.in && fetch(in_, i - s.cmd, d) != word(End::client, i, d)) {
                differs("the host's", i, d, fetch(in_, i - s.cmd, d), word(End::client, i, d));
                ok = false;
            }
        }
        const size_t end = s.in ? static_cast<size_t>(r.len) * access(d) : 0u;
        if (ok && in_[end] != 0xEEu) {
            say(s.name, " wrote past the end of its buffer, or to one it was not given");
            ok = false;
        }
        return ok;
    }

    template <typename Task>
    static void requests(const char* engine_name, SpiEngine engine, Rate clock) {
        auto& bench = Desk::bench;
        for (const Shape& s : shapes) {
            bool ok = true;
            for (const SpiMode m : modes) {
                // One frame, the FIFO's depth and its two neighbours, and past it.
                for (const uint16_t len : {1, 2, 3, 7, 8, 9, 15, 16, 17, 100}) {
                    ok = ok && (s.data || len == 1u ? transact<Task>(s, m, Size::bits8, len, clock, engine) : true);
                }
                for (const uint16_t len : {1, 4, 8, 9, 21}) {
                    ok = ok && transact<Task>(s, m, Size::bits16, len, clock, engine);
                }
            }
            for (const uint8_t bits : {4, 5, 12, 17, 24, 32}) {
                if (bits <= H::max_bits) {
                    ok = ok && transact<Task>(s, SpiMode::mode0, size_of(bits), 11, clock, engine);
                }
            }
            print(typename Desk::Console{}, "    ", s.name, crlf);
            bench.verdict(engine_name, ": in every mode, at every length and width, exact", ok);
        }
    }

    /// The kernel clock taken away and given back: a request finds no wire
    /// time at all.
    static void kernel_off(bool off) {
        H::kernel_clock(off ? Desk::no_kernel_code : C::template kernel_code<Desk::host>(C::kernel_default));
    }
    /// A request that dies on a dead clock, not before the wire could have
    /// carried it, its lines let go, and the next one exact.
    template <typename Task>
    static bool stalls(const Shape& s, SpiEngine engine, Rate clock) {
        const auto r = request<Task>(s, SpiMode::mode0, Size::bits8, 3, clock, engine);
        kernel_off(true);
        const uint32_t t0 = Desk::cycles();
        const SpiStart a = Task::start(r);
        const uint32_t took = Desk::cycles() - t0;
        kernel_off(false);
        const bool ok = a.ended && a.status == spi_stalled && Task::status() == spi_stalled && lines_high() &&
                        took >= 3u * frame_cycles(Size::bits8, clock) && !H::enabled();
        if (!ok) {
            say("a dead clock: ended ", a.ended, ", status ", a.status, ", after ", took, " cycles");
        }
        return ok && transact<Task>(shapes[0], SpiMode::mode3, Size::bits8, 5, clock, engine);
    }
    /// Refused: the answer is the call's own, and no line moves.
    template <typename Task>
    static bool refuses(const typename Task::Request& r) {
        const uint16_t heard = ear_.heard;
        const SpiStart a = Task::start(r);
        const bool ok = a.ended && a.status == spi_rejected && lines_high();
        settle();
        return ok && ear_.heard == heard;
    }

    static void host_task() {
        auto& bench = Desk::bench;
        quiet();
        const auto clock = tempo();
        if (!clock) {
            bench.skip_rest("this core is too slow for a client in an interrupt, even at kernel/256");
            return;
        }
        say("at ", rate_name[static_cast<uint8_t>(*clock)]);
        HostNss::output(true);
        DcPad::output(true);
        bench.verdict("init()", Host::init(Desk::clock));
        requests<Host>("polled", SpiEngine::polled, *clock);

        // The answers' path at the wires' own top rate, against a client that
        // needs no core: a FIFO full of answers.
        bool fast = true;
        for (const SpiMode m : modes) {
            const uint8_t n = depth(Size::bits8);
            const auto r = request<Host>(shapes[0], m, Size::bits8, n, Desk::fastest, SpiEngine::polled);
            Host::prime(m, Desk::fastest);
            fast = Client::init(Desk::clock, {.mode = m, .nss_pull = false}) && Client::arm(n) && fast;
            load<P>(End::client, Size::bits8, n);
            fast = Host::start(r).status == spi_ok && fast;
            Frames in{};
            const uint8_t heard = unload<P>(Size::bits8, in);
            fast = fast && right("the client's", End::host, Size::bits8, in, heard, n);
            for (uint8_t i = 0; i < n; ++i) {
                fast = fast && in_[i] == word(End::client, i, Size::bits8);
            }
        }
        bench.verdict("polled: the FIFO's depth at the fastest rate, in every mode", fast);

        // An empty request ends at once and moves nothing.
        (void)listen(SpiMode::mode0, Size::bits8, 4);
        auto r = request<Host>(shapes[0], SpiMode::mode0, Size::bits8, 0, *clock, SpiEngine::polled);
        const SpiStart empty = Host::start(r);
        bench.verdict("a request of no frames: spi_ok, the select not moved",
                      empty.ended && empty.status == spi_ok && lines_high() && ear_.heard == 0u);
        bench.verdict("a host without engines refuses a request for them",
                      refuses<Host>(request<Host>(shapes[4], SpiMode::mode0, Size::bits8, 3, *clock, SpiEngine::dma)));
        if constexpr (H::max_bits < 32u) {
            bench.verdict("frames wider than the class: refused",
                          refuses<Host>(request<Host>(shapes[4], SpiMode::mode0, Size::bits17, 3, *clock,
                                                      SpiEngine::polled)));
        }
        deafen();
        bench.verdict("no kernel clock: spi_stalled, no sooner than the wire's time, and the next one exact",
                      stalls<Host>(shapes[0], SpiEngine::polled, *clock) && stalls<Host>(shapes[1], SpiEngine::polled, *clock));

        // The bound is a count of 32 bits: 65535 frames of the widest at the
        // slowest rate with fifteen periods between two pass it, or fit it
        // where the core is slow, and then the request is not made.
        (void)Host::init(Desk::clock, typename Host::Config{.frame_gap = 15});
        const uint64_t bound = (65535ull + 2u) * (core_cycles((H::max_bits + 15ull) * 256u) + 1u);
        if (bound > 0xFFFF'FFFFull) {
            auto too_long = request<Host>(shapes[3], SpiMode::mode0, widest, 1, Rate::div256, SpiEngine::polled);
            too_long.len = 0xFFFF;
            bench.verdict("a request whose bound passes 32 bits: refused", refuses<Host>(too_long));
        } else {
            say("65535 frames fit a bound of 32 bits here");
        }
        // The setup time stands between the select and the first clock.
        (void)Host::init(Desk::clock);
        r = request<Host>(shapes[0], SpiMode::mode0, Size::bits8, 1, *clock, SpiEngine::polled);
        const auto lasts = [&r] {
            typename C::Guard guard;   // nothing but the request between the two readings
            const uint32_t t0 = Desk::cycles();
            (void)Host::start(r);
            return Desk::cycles() - t0;
        };
        // A core whose program sits in a slow memory behind a cache takes longer
        // over the first of these requests than over the next, and a wait on a
        // counter does not show it: a bare one that paid for it would be taken
        // for a setup cut short. So one is made that is not counted.
        (void)lasts();
        const uint32_t bare = lasts();
        r.cs_setup_us = 200;
        const uint32_t held = lasts();
        bench.verdict("cs_setup_us = 200: the request lasts that much longer, at the least",
                      held + 2u * turn() + us(1) >= bare + us(200));
        Host::release();

        if constexpr (engines) {
            bench.verdict("init() with engines", DmaHost::init(Desk::clock));
            requests<DmaHost>("engines", SpiEngine::dma, *clock);
            requests_beside(*clock);
            DmaHost::release();
        }
        Client::release();
        quiet();
    }
    /// What only a host with engines meets: a second request under the first,
    /// a buffer the channels cannot take, a command that dies ahead of its
    /// block.
    static void requests_beside(Rate clock) {
        auto& bench = Desk::bench;
        DmaHost::prime(SpiMode::mode0, clock);
        (void)listen(SpiMode::mode0, Size::bits8, 20);
        const auto r = request<DmaHost>(shapes[0], SpiMode::mode0, Size::bits8, 20, clock, SpiEngine::dma);
        ends_ = 0;
        const SpiStart first = DmaHost::start(r);
        const SpiStart second = DmaHost::start(r);
        auto polled = r;
        polled.engine = SpiEngine::polled;
        const SpiStart third = DmaHost::start(polled);
        bool ok = wait([] { return ends_ != 0u; }, patience(20, Size::bits8, clock));
        ok = ok && DmaHost::status() == spi_ok && wait([] { return ear_.heard >= 20u; }, us(100)) && ear_.heard == 20u;
        for (uint16_t i = 0; ok && i < 20u; ++i) {
            ok = ear_.frame[i] == word(End::host, i, Size::bits8) && in_[i] == word(End::client, i, Size::bits8);
        }
        bench.verdict("a request under one in flight is refused, and the first is whole",
                      !first.ended && second.ended && second.status == spi_rejected && third.ended &&
                          third.status == spi_rejected && ok && ends_ == 1u);

        // A beat of two or four bytes takes no odd address.
        bool odd = true;
        for (const Size d : {Size::bits16, widest}) {
            for (const bool out : {true, false}) {
                auto q = request<DmaHost>(shapes[0], SpiMode::mode0, d, 2, clock, SpiEngine::dma);
                if (out) {
                    q.tx = lend<Lease::reply>(static_cast<const uint8_t*>(out_.data() + 1));
                } else {
                    q.rx = lend<Lease::reply>(in_.data() + 1);
                }
                odd = refuses<DmaHost>(q) && odd;
            }
        }
        bench.verdict("wide frames at an odd address: refused, the wire untouched", odd);
        auto q = request<DmaHost>(shapes[3], SpiMode::mode0, widest, 1, clock, SpiEngine::dma);
        q.len = static_cast<uint16_t>(C::dma_max_bytes / access(widest) + 1u);
        bench.verdict("a block longer than a channel's: refused", refuses<DmaHost>(q));
        deafen();
        bench.verdict("a command dead before its block: spi_stalled, both lines high, and the next one exact",
                      stalls<DmaHost>(shapes[4], SpiEngine::dma, clock));
    }

    // =============================================================================
    // k - the client task
    // =============================================================================
    // SpiClient's polled runs, in this context, against a host that lives in
    // its interrupt. While a frame crosses the run has the core to itself. The
    // host first clocks four frames with the select high - the time the run
    // needs to arm its window and fill its FIFO - and then opens the window.

    struct Pump {
        volatile bool live = false;
        bool lead = false;         ///< the four frames nobody hears
        bool padless = false;      ///< the window is on no pad: TI's pulses, or the client's SSI
        uint16_t n = 0;            ///< frames of the window
        uint16_t cut = 0;          ///< the select raised inside the frame after this many; 0: after the last
        volatile bool inside = false;      ///< and it was inside
        volatile uint16_t counted = 0;     ///< the client's CTSIZE just before
        uint16_t sent = 0;
        volatile uint16_t got = 0;
        Config c{};
        std::array<uint32_t, longest> back{};
    };
    static void pump_start(uint16_t n) {
        (void)H::size(n);
        (void)H::enable();
        H::clear(Flag::clearable);
        pump_.sent = 0;
        pump_.got = 0;
        while (pump_.sent < n && pump_.sent < depth(pump_.c.bits)) {
            put<H>(pump_.c.bits, word(End::host, pump_.sent, pump_.c.bits));
            pump_.sent = static_cast<uint16_t>(pump_.sent + 1u);
        }
        H::start();
    }
    static void pump() {
        const uint32_t up = H::pending();
        const uint16_t n = pump_.lead ? uint16_t{4} : pump_.n;
        while (pump_.got < n && ((H::status() & Sr::rxp) != 0u || (up & Sr::eot) != 0u)) {
            const uint16_t at = pump_.got;
            pump_.back[at] = get<H>(pump_.c.bits);
            pump_.got = static_cast<uint16_t>(at + 1u);
            if (pump_.sent < n) {
                put<H>(pump_.c.bits, word(End::host, pump_.sent, pump_.c.bits));
                pump_.sent = static_cast<uint16_t>(pump_.sent + 1u);
            }
        }
        if (!pump_.lead && pump_.cut != 0u && pump_.got == pump_.cut) {
            // The frame before came with its last sample, so four periods and a
            // half from here are four or five bits into this one.
            pause(core_cycles(9u * spi_division(pump_.c.clock) / 2u));
            pump_.counted = P::remaining();
            HostNss::set();
            pump_.inside = (H::status() & Sr::rxp) == 0u;
            pump_.cut = 0;
        }
        if ((up & Sr::eot) == 0u) {
            return;
        }
        (void)at_rest(pump_.c);   // half a period at most
        H::disable();
        if (pump_.lead) {
            pump_.lead = false;
            if (!pump_.padless) {
                HostNss::clear();
            } else if (pump_.c.format == SpiFrameFormat::ti) {
                HostNss::function(Desk::host_pins.nss.function, {.speed = Desk::host_pins.speed});
            } else {
                Client::select(true);
            }
            if (pump_.n != 0u) {
                pump_start(pump_.n);
                return;
            }
        }
        HostNss::set();
        H::interrupts(Irq::all, false);
        pump_.live = false;
    }
    /// A window of `n` frames, on its way; `cut` closes it inside the frame
    /// after that many.
    static bool open_window(const Config& c, uint16_t n, uint16_t cut = 0, bool padless = false) {
        pump_ = {};
        pump_.padless = padless;
        pump_.n = n;
        pump_.cut = cut;
        pump_.c = c;
        pump_.lead = true;
        pump_.live = true;
        H::disable();
        const bool ok = H::configure(c);
        H::interrupts(Irq::rxp | Irq::eot, true);
        pump_start(4);
        return ok;
    }
    static bool window_over(uint16_t n) {
        return wait([] { return !pump_.live; }, patience(n + 4u, pump_.c.bits, pump_.c.clock));
    }

    enum class Verb : uint8_t { exchange, answer, receive };

    /// One run of `len` frames against a window of `clocked`. `kept` is the
    /// length of exchange()'s other span where it is not `len`; `unread` puts a
    /// window nobody reads ahead of the run's.
    template <typename T>
    static bool run(Verb verb, SpiMode mode, Size d, uint16_t len, uint16_t clocked, typename Client::RunEnd due_end,
                    uint16_t due_count, uint16_t kept = 0, bool unread = false) {
        static std::array<T, longest> out, in;
        for (uint16_t i = 0; i < longest; ++i) {
            out[i] = static_cast<T>(word(End::client, i, d));
        }
        in.fill(static_cast<T>(0xEEEE'EEEEu));
        const Config c = calling(rate_of(d, 30).value_or(Rate::div256), d, mode);
        H::disable();
        (void)H::configure(c);
        wires();
        if (!Client::init(Desk::clock, {.mode = mode, .bits = d, .drive_output = verb != Verb::receive})) {
            return false;
        }
        // A count of the run's budget is a register access at the least: the
        // window's whole time in cycles is never too short a budget.
        const uint32_t budget = patience(clocked + 4u, d, c.clock);
        if (unread) {
            (void)Client::arm(9);
            (void)open_window(c, 5);
            (void)window_over(5);
        }
        const uint16_t room = kept != 0u ? kept : len;
        (void)open_window(c, clocked);
        const typename Client::Run r =
            verb == Verb::exchange
                ? Client::exchange(std::span<const T>(out.data(), len), std::span<T>(in.data(), room), budget)
            : verb == Verb::answer ? Client::answer(std::span<const T>(out.data(), len), budget)
                                   : Client::receive(std::span<T>(in.data(), len), budget);
        const bool over = window_over(clocked);
        bool ok = over && r.end == due_end && r.count == due_count;
        if (!ok) {
            say("a run of ", len, " times ", width(d), " bits in a window of ", clocked, ": count ", r.count, ", end ",
                static_cast<uint8_t>(r.end), ", window over ", over);
        }
        const uint16_t crossed = std::min(std::min(len, room), clocked);
        for (uint16_t i = 0; ok && i < crossed; ++i) {
            if (verb != Verb::answer && in[i] != static_cast<T>(word(End::host, i, d))) {
                differs("the run's", i, d, in[i], word(End::host, i, d));
                ok = false;
            }
            if (ok && verb != Verb::receive && pump_.back[i] != word(End::client, i, d)) {
                differs("the host's", i, d, pump_.back[i], word(End::client, i, d));
                ok = false;
            }
        }
        if (ok && verb != Verb::answer && in[crossed] != static_cast<T>(0xEEEE'EEEEu)) {
            say("the run wrote past what crossed");
            ok = false;
        }
        return ok;
    }

    static void client_task() {
        auto& bench = Desk::bench;
        using RunEnd = typename Client::RunEnd;
        quiet();
        if (!tempo()) {
            bench.skip_rest("this core is too slow for a host in an interrupt, even at kernel/256");
            return;
        }
        HostNss::output(true);
        C::Interrupts::enable(H::irq());
        for (const Verb v : {Verb::exchange, Verb::receive, Verb::answer}) {
            bool bytes = true;
            bool words = true;
            bool longs = true;
            for (const SpiMode m : modes) {
                for (const uint16_t len : {1, 2, 8, 15, 16, 17, 40}) {
                    bytes = bytes && run<uint8_t>(v, m, Size::bits8, len, len, RunEnd::complete, len);
                }
                for (const uint16_t len : {1, 3, 8, 9}) {
                    words = words && run<uint16_t>(v, m, Size::bits16, len, len, RunEnd::complete, len);
                }
                if constexpr (H::max_bits == 32u) {
                    for (const uint16_t len : {1, 5}) {
                        longs = longs && run<uint32_t>(v, m, Size::bits32, len, len, RunEnd::complete, len);
                    }
                }
            }
            bytes = bytes && run<uint8_t>(v, SpiMode::mode0, Size::bits7, 7, 7, RunEnd::complete, 7);
            words = words && run<uint16_t>(v, SpiMode::mode0, Size::bits11, 5, 5, RunEnd::complete, 5);
            const char* const name = v == Verb::exchange  ? "exchange(): "
                                     : v == Verb::receive ? "receive(): "
                                                          : "answer(): ";
            bench.verdict(name, "1 to 40 byte frames in every mode, complete and exact", bytes);
            bench.verdict(name, "1 to 9 half-word frames in every mode, complete and exact", words);
            if constexpr (H::max_bits == 32u) {
                bench.verdict(name, "word frames in every mode, complete and exact", longs);
            }
            // answer() counts the answers it wrote, the FIFO's lead included.
            const uint16_t nine = v == Verb::answer ? 9 : 5;
            const uint16_t six = v == Verb::answer ? 6 : 3;
            bench.verdict(name, "a window that closes first ends it with what had crossed",
                          run<uint8_t>(v, SpiMode::mode0, Size::bits8, std::min<uint8_t>(9, depth(Size::bits8)), 5,
                                       RunEnd::closed, std::min<uint16_t>(nine, depth(Size::bits8))) &&
                              run<uint16_t>(v, SpiMode::mode1, Size::bits16, std::min<uint8_t>(6, depth(Size::bits16)), 3,
                                            RunEnd::closed, std::min<uint16_t>(six, depth(Size::bits16))));
            bench.verdict(name, "a window longer than the run: complete, the rest not its own",
                          run<uint8_t>(v, SpiMode::mode0, Size::bits8, 6, 9, RunEnd::complete, 6));
        }
        bench.verdict("exchange(): as long as the shorter of its two spans",
                      run<uint8_t>(Verb::exchange, SpiMode::mode0, Size::bits8, 3, 3, RunEnd::complete, 3, 5) &&
                          run<uint8_t>(Verb::exchange, SpiMode::mode0, Size::bits8, 5, 3, RunEnd::complete, 3, 3));
        bench.verdict("exchange(): what an earlier window left unread is none of it",
                      run<uint8_t>(Verb::exchange, SpiMode::mode0, Size::bits8, 6, 6, RunEnd::complete, 6, 0, true));

        // Nobody selects: each run gives up on its budget, a zero one at once.
        (void)Client::init(Desk::clock, {});
        static std::array<uint8_t, 4> some{};
        const auto a = Client::exchange(std::span<const uint8_t>(some), std::span<uint8_t>(some), 50);
        const auto b = Client::receive(std::span<uint8_t>(some), 50);
        const auto c = Client::receive(std::span<uint8_t>(some), 0);
        const auto d = Client::answer(std::span<const uint8_t>(some), 50);
        bench.verdict("no window: a run ends stalled on its budget, with no frame",
                      a.end == RunEnd::stalled && a.count == 0u && b.end == RunEnd::stalled && b.count == 0u &&
                          c.end == RunEnd::stalled && c.count == 0u && d.end == RunEnd::stalled);
        // Selected and never clocked: the same end, past the select.
        HostNss::clear();
        settle();
        const auto e = Client::exchange(std::span<const uint8_t>(some), std::span<uint8_t>(some), 50);
        const auto f = Client::receive(std::span<uint8_t>(some), 50);
        const auto g = Client::answer(std::span<const uint8_t>(some), 50);
        HostNss::set();
        bench.verdict("selected and never clocked: stalled as well",
                      e.end == RunEnd::stalled && e.count == 0u && f.end == RunEnd::stalled && f.count == 0u &&
                          g.end == RunEnd::stalled && g.count == 4u);
        const auto none = Client::exchange(std::span<const uint8_t>(), std::span<uint8_t>(some), 50);
        const auto zero = Client::receive(std::span<uint8_t>(), 50);
        const auto nil = Client::answer(std::span<const uint8_t>(), 50);
        bench.verdict("a run of no frames is complete at once",
                      none.end == RunEnd::complete && none.count == 0u && zero.end == RunEnd::complete &&
                          nil.end == RunEnd::complete);
        Client::release();
        for (const SpiFrameFormat f : {SpiFrameFormat::ti, SpiFrameFormat::motorola}) {
            no_window(f);
        }
        quiet();
    }

    /// The runs of a client whose window is on no pad, its pins naming an NSS
    /// all the same: TI mode, where the pad pulses with every frame (58.5.1),
    /// and the software select, where the pad is the program's - here an output
    /// that says high from before init() to after release(). The frames ahead of
    /// the window find the pad held low, or SSI at its other level.
    static void no_window(SpiFrameFormat f) {
        auto& bench = Desk::bench;
        using RunEnd = typename Client::RunEnd;
        const bool ti = f == SpiFrameFormat::ti;
        const char* const name = ti ? "TI mode: " : "the software select: ";
        quiet();
        C::Interrupts::enable(H::irq());
        Config c = calling(rate_of(Size::bits8, 30).value_or(Rate::div256));
        c.format = f;
        constexpr uint16_t n = 12;
        static std::array<uint8_t, n> out, in;
        for (uint16_t i = 0; i < n; ++i) {
            out[i] = static_cast<uint8_t>(word(End::client, i, c.bits));
        }
        for (const Verb v : {Verb::exchange, Verb::receive, Verb::answer}) {
            H::disable();
            (void)H::configure(c);
            wires();
            if (ti) {
                HostNss::output(false);
            } else {
                ClientNss::output(true);
            }
            in.fill(0xEE);
            bool ok = Client::init(Desk::clock, {.nss = ti ? SpiV5Nss::hardware_input : SpiV5Nss::software, .format = f});
            Client::select(ti);
            const uint32_t budget = patience(n + 4u, c.bits, c.clock);
            ok = open_window(c, n, 0, true) && ok;
            const typename Client::Run r =
                v == Verb::exchange ? Client::exchange(std::span<const uint8_t>(out), std::span<uint8_t>(in), budget)
                : v == Verb::answer ? Client::answer(std::span<const uint8_t>(out), budget)
                                    : Client::receive(std::span<uint8_t>(in), budget);
            ok = window_over(n) && ok && r.end == RunEnd::complete && r.count == n;
            for (uint16_t i = 0; ok && i < n; ++i) {
                ok = (v == Verb::answer || in[i] == word(End::host, i, c.bits)) &&
                     (v == Verb::receive || pump_.back[i] == out[i]);
            }
            bench.verdict(name, v == Verb::exchange  ? "exchange(), twelve frames whole, whatever the NSS pad says"
                                : v == Verb::receive ? "receive(), the same"
                                                     : "answer(), the same", ok);
        }
        H::disable();
        Client::release();
        if (!ti) {
            // Nothing else drives the select's wire: a pull the other way asks
            // whether the program's output still does.
            HostNss::input(C::PinPull::down);
            settle();
            bench.verdict(name, "the pad named as NSS is still the program's output, high", HostNss::read());
        }
    }

    // =============================================================================
    // l - one-way links
    // =============================================================================

    static void one_way() {
        auto& bench = Desk::bench;
        quiet();
        using Way = SpiV5Communication;
        const auto way = [](Config c, Way w, bool out = false) {
            c.communication = w;
            c.half_duplex_transmit = out;
            return c;
        };
        const Config both = calling();
        const Size d = both.bits;

        // A receive-only host needs no frame to send: it clocks its count and
        // stops (58.4.12).
        Config c = way(both, Way::receive_only);
        Burst b;
        bool ok = stage(c, answering(both), 6);
        load<P>(End::client, d, 6);
        (void)H::enable();
        go(b, c, 6);
        b.answered = unload<H>(d, b.at_host);
        b.heard = unload<P>(d, b.at_client);
        done();
        bench.verdict("a receive-only host clocks its count with nothing written, and reads it exact",
                      ok && b.ran && right("the host's", End::client, d, b.at_host, b.answered, 6) && b.heard == 6u);

        // What does not receive keeps nothing, however long the run.
        c = way(both, Way::transmit_only);
        const Long l = [&] {
            Long r;
            r.ran = stage(c, answering(both), 24);
            (void)H::enable();
            uint16_t sent = 0;
            uint16_t said = 0;
            H::start();
            r.ran = wait(
                        [&] {
                            if (said < 24u && (P::status() & Sr::txp) != 0u) {
                                put<P>(d, word(End::client, said++, d));
                            }
                            if (sent < said && sent - r.heard < depth(d) && (H::status() & Sr::txp) != 0u) {
                                put<H>(d, word(End::host, sent++, d));
                            }
                            if ((P::status() & Sr::rxp) != 0u) {
                                r.exact = get<P>(d) == word(End::host, r.heard, d) && r.exact;
                                ++r.heard;
                            }
                            return r.heard == 24u;
                        },
                        patience(24, d, c.clock) + 1000u * turn()) &&
                    until<H>(Sr::eot, patience(1, d, c.clock)) && at_rest(c) && r.ran;
            return r;
        }();
        const uint32_t left = H::status() & (Sr::ovr | Sr::rxp | Sr::rxwne);
        done();
        bench.verdict("a transmit-only host: the client hears all, the host keeps nothing and does not overrun",
                      l.ran && l.exact && left == 0u);

        Config k = way(answering(both), Way::receive_only);
        ok = stage(both, k, 4);
        HostMiso::function(Desk::host_pins.miso.function, {.pull = C::PinPull::up});
        (void)H::enable();
        load<H>(End::host, d, 4);
        settle();
        b = {};
        go(b, both, 4);
        b.answered = unload<H>(d, b.at_host);
        b.heard = unload<P>(d, b.at_client);
        done();
        bench.verdict("a receive-only client hears all, drives nothing and does not under-run",
                      ok && b.ran && right("the client's", End::host, d, b.at_client, b.heard, 4) && b.at_host[0] == 0xFFu &&
                          b.at_host[3] == 0xFFu && (b.client_flags & Sr::udr) == 0u);
        k = way(answering(both), Way::transmit_only);
        b = burst(both, k, 4);
        done();
        bench.verdict("a transmit-only client answers all and keeps nothing",
                      b.ran && right("the host's", End::client, d, b.at_host, b.answered, 4) && b.heard == 0u &&
                          (b.client_flags & Sr::ovr) == 0u);

        // One line for both ways (58.4.4): the host's is its MOSI, the
        // client's its MISO, and IOSWP puts the client's on the MOSI wire too.
        // MISO's wire is left alone.
        bool lines = true;
        for (const bool from_host : {true, false, true}) {
            c = way(both, Way::half_duplex, from_host);
            k = way(answering(both), Way::half_duplex, !from_host);
            k.swap_data_pads = true;
            ok = stage(c, k, 5);
            HostMiso::release();
            ClientMiso::release();
            ClientMosi::function(Desk::client_pins.mosi.function, {.speed = Desk::client_pins.speed});
            if (!from_host) {
                load<P>(End::client, d, 5);
            }
            (void)H::enable();
            if (from_host) {
                load<H>(End::host, d, 5);
            }
            b = {};
            go(b, c, 5);
            b.answered = unload<H>(d, b.at_host);
            b.heard = unload<P>(d, b.at_client);
            done();
            lines = lines && ok && b.ran &&
                    (from_host ? right("the client's", End::host, d, b.at_client, b.heard, 5) && b.answered == 0u
                               : right("the host's", End::client, d, b.at_host, b.answered, 5) && b.heard == 0u);
        }
        bench.verdict("a single line, turned round twice: five frames each way, exact", lines);

        // Both ends' data pads swapped: the link is whole again, with each
        // signal on the other wire.
        c = both;
        c.swap_data_pads = true;
        ok = stage(c, answering(c), 5);
        HostMiso::function(Desk::host_pins.miso.function, {.speed = Desk::host_pins.speed});
        ClientMosi::function(Desk::client_pins.mosi.function, {.speed = Desk::client_pins.speed});
        load<P>(End::client, d, 5);
        (void)H::enable();
        load<H>(End::host, d, 5);
        b = {};
        go(b, c, 5);
        b.answered = unload<H>(d, b.at_host);
        b.heard = unload<P>(d, b.at_client);
        done();
        bench.verdict("MISO and MOSI swapped at both ends, exact", ok && exact(b, d, 5));
        quiet();
    }

    // =============================================================================
    // m - the host task between requests
    // =============================================================================

    static uint32_t rate_set() { return Cfg1::mbr.in(H::regs().CFG1); }

    static void host_life() {
        auto& bench = Desk::bench;
        quiet();
        HostNss::output(true);
        DcPad::output(true);

        // The ceiling: init()'s own, or the pad's; a request may be slower
        // than it and never faster.
        const uint32_t sixteenth = kernel_hz / 16u;
        bool ok = Host::init(Desk::clock, sixteenth);
        ok = ok && Host::ceiling_clock() == Rate::div16 && Host::max_sck_hz() == sixteenth &&
             Host::reference_hz() == kernel_hz && Host::core_hz() == Desk::Clock::hz;
        ok = ok && Host::sck_hz(Rate::div2) == sixteenth && Host::sck_hz(Rate::bypass) == sixteenth &&
             Host::sck_hz(Rate::div64) == kernel_hz / 64u && Host::clock_for(kernel_hz / 32u) == Rate::div32 &&
             Host::clock_for(kernel_hz / 32u - 1u) == Rate::div64 && !Host::clock_for(kernel_hz / 256u - 1u);
        Host::prime(SpiMode::mode0, Rate::bypass);
        ok = ok && rate_set() == 3u && (H::regs().CFG1 & Cfg1::bpass) == 0u;
        Host::prime(SpiMode::mode0, Rate::div128);
        bench.verdict("a ceiling at init(): what is faster runs at it, what is slower as asked", ok && rate_set() == 6u);
        ok = Host::init(Desk::clock) && Host::max_sck_hz() == C::sck_ceiling_hz(Desk::host_pins.sck);
        bench.verdict("no ceiling given: the SCK pad's own", ok);
        using Life = typename Host::Config;
        bench.verdict("init() refuses a ceiling under kernel/256 and a gap past fifteen periods",
                      !Host::init(Desk::clock, kernel_hz / 256u - 1u) && !Host::init(Desk::clock, Life{.frame_gap = 16}));

        // prime() is the setting with no frame: SCK rests where the mode wants
        // it before anything is selected.
        ok = Host::init(Desk::clock);
        const uint32_t frames_before = H::remaining();
        Host::prime(SpiMode::mode3, Rate::div8, Size::bits11);
        settle();
        const bool high = HostSck::read();
        ok = ok && Cfg1::dsize.in(H::regs().CFG1) == 10u && (H::regs().CFG2 & (Cfg2::cpol | Cfg2::cpha)) == (Cfg2::cpol | Cfg2::cpha);
        Host::prime(SpiMode::mode0, Rate::div8);
        settle();
        bench.verdict("prime(): the mode, the rate and the frame in the registers, SCK at the mode's rest",
                      ok && high && !HostSck::read() && H::remaining() == frames_before && !H::enabled());

        const auto clock = tempo();
        if (clock) {
            // The bit order is the bus's: it holds from request to request.
            // Each turn is judged first on the setting the last request had.
            const auto same = [&] {
                return transact<Host>(shapes[0], SpiMode::mode1, Size::bits8, 9, *clock, SpiEngine::polled);
            };
            ok = same();
            Host::bit_order(true);
            ok = Host::lsb_first() && same() &&
                 transact<Host>(shapes[4], SpiMode::mode2, Size::bits12, 4, *clock, SpiEngine::polled) && same() && ok;
            Host::bit_order(false);
            ok = ok && !Host::lsb_first() && same();
            bench.verdict("bit_order(): LSB first for every request until it is turned back", ok);

            // A select the caller frames: no pad in the request.
            Host::prime(SpiMode::mode2, *clock);
            ok = listen(SpiMode::mode2, Size::bits8, 10);
            auto r = request<Host>(shapes[0], SpiMode::mode2, Size::bits8, 5, *clock, SpiEngine::polled);
            r.cs = {};
            r.dc = {};
            HostNss::clear();
            ok = Host::start(r).status == spi_ok && !HostNss::read() && Host::start(r).status == spi_ok && ok;
            HostNss::set();
            ok = wait([] { return ear_.heard >= 10u; }, us(100)) && ok;
            deafen();
            for (uint8_t i = 0; i < 5u; ++i) {
                ok = ok && ear_.frame[i] == word(End::host, i, Size::bits8) && ear_.frame[5u + i] == ear_.frame[i];
            }
            bench.verdict("two requests with no select of their own, in one window of the caller's", ok);

            ok = Host::init(Desk::clock) && transact<Host>(shapes[0], SpiMode::mode0, Size::bits8, 4, *clock, SpiEngine::polled) &&
                 Host::recover() && transact<Host>(shapes[0], SpiMode::mode0, Size::bits8, 4, *clock, SpiEngine::polled);
            Host::release();
            const bool off = !H::bus_clock();
            ok = ok && off && Host::init(Desk::clock) &&
                 transact<Host>(shapes[4], SpiMode::mode3, Size::bits16, 4, *clock, SpiEngine::polled);
            bench.verdict("recover(), release() and a second init(): the next request exact each time", ok);
        } else {
            bench.skip("this core is too slow for a client in an interrupt, even at kernel/256");
        }

        // The frame gap is the bus's: a request's frames stand that far apart.
        const uint8_t n = depth(Size::bits8);
        const auto lasts = [&](uint8_t gap) {
            (void)Host::init(Desk::clock, Life{.frame_gap = gap});
            const auto r = request<Host>(shapes[1], SpiMode::mode0, Size::bits8, n, Rate::div64, SpiEngine::polled);
            Host::prime(SpiMode::mode0, Rate::div64);
            const uint32_t t0 = Desk::cycles();
            (void)Host::start(r);
            return Desk::cycles() - t0;
        };
        const uint32_t close = lasts(0);
        judge("Config::frame_gap = 10", ": ten SCK periods between the frames of a request", lasts(10), close,
              (n - 1u) * 10ull * 64u);

        // The clock task's questions. The kernel clock here does not follow the
        // core, so any rate will do, and the bounds follow it.
        (void)Host::init(Desk::clock, sixteenth);
        ok = Host::serves(1'000'000) && Host::prepare(Desk::Clock::hz / 2u) == ClockReady::ready;
        Host::commit(Desk::Clock::hz / 2u);
        ok = ok && Host::core_hz() == Desk::Clock::hz / 2u && Host::reference_hz() == kernel_hz &&
             Host::ceiling_clock() == Rate::div16;
        ok = ok && Host::fail_over(Desk::Clock::hz) && !Host::clock_lost() && Host::core_hz() == Desk::Clock::hz;
        Host::release();
        bench.verdict("prepare(), commit() and fail_over(): the core's rate followed, SCK's kept",
                      ok && Host::prepare(Desk::Clock::hz) == ClockReady::ready);
        Client::release();
        quiet();
    }

    // =============================================================================
    // n - the interrupt line, source by source
    // =============================================================================

    /// Whether `source` alone reaches S's line at the interrupt controller, the
    /// vector shut: down before its enable is written, up after.
    template <typename S>
    static bool reaches(uint32_t source) {
        S::interrupts(Irq::all, false);
        settle();
        Desk::clear_pending(S::irq());
        settle();
        const bool before = Desk::pending(S::irq());
        S::interrupts(source, true);
        settle();
        const bool after = Desk::pending(S::irq());
        S::interrupts(Irq::all, false);
        settle();
        Desk::clear_pending(S::irq());
        return !before && after;
    }
    template <typename S>
    static bool told(uint32_t source, uint32_t flag) {
        S::interrupts(source, true);
        const bool ok = (S::pending() & flag) == flag;
        S::interrupts(source, false);
        return ok && (S::pending() & flag) == 0u;
    }
    static void interrupts() {
        auto& bench = Desk::bench;
        quiet();
        const Config c = calling();
        const Size d = c.bits;

        bool ok = stage(c, answering(c), 3) && H::enable();
        bench.verdict("RXPIE with nothing received: the line stays down", ok && !reaches<P>(Irq::rxp));
        bench.verdict("TXPIE: up while the transmit FIFO has room", reaches<H>(Irq::txp) && told<H>(Irq::txp, Sr::txp));
        H::interrupts(Irq::txp | Irq::dxp, true);
        load<H>(End::host, d, 3);
        bench.verdict("the last frame of the run written: TXTF, which takes TXPIE and DXPIE down",
                      H::interrupts() == 0u && reaches<H>(Irq::txtf));
        load<P>(End::client, d, 3);
        bench.verdict("EOTIE before the run's end: the line stays down", !reaches<H>(Irq::eot));
        Burst b;
        go(b, c, 3);
        bench.verdict("EOTIE after it: up", b.ran && reaches<H>(Irq::eot) && told<H>(Irq::eot, Sr::eot));
        bench.verdict("RXPIE: up while a frame stands", reaches<P>(Irq::rxp) && told<P>(Irq::rxp, Sr::rxp));
        done();
        bench.verdict("with SPE down no flag of a run reaches the line", !reaches<H>(Irq::all) && !reaches<P>(Irq::all));

        // DXP: a packet to read and room for one, in an endless run.
        ok = stage(c, answering(c), 0) && H::enable();
        const bool none = !reaches<P>(Irq::dxp);
        load<P>(End::client, d, 1);
        load<H>(End::host, d, 1);
        H::start();
        ok = until<P>(Sr::rxp, patience(1, d, c.clock)) && ok;
        ok = at_rest(c) && ok;
        bench.verdict("DXPIE: up when there is a frame to read and room for one", ok && none && reaches<P>(Irq::dxp));
        H::suspend();
        ok = until<H>(Sr::susp, patience(1, d, c.clock));
        // TXC is EOTIE's too and is up as well; SUSP alone cannot be told from
        // it at the line.
        bench.verdict("EOTIE: up for a suspended run", ok && reaches<H>(Irq::eot));
        done();

        // The errors, each staged at the client.
        Config k = answering(c);
        k.communication = SpiV5Communication::receive_only;
        const Long l = carry(c, k, static_cast<uint16_t>(depth(d) + 1u), true, false);
        bench.verdict("OVRIE: up for an overrun, down once it is cleared", l.ran && reaches<P>(Irq::overrun) && [] {
            P::clear(Flag::overrun);
            return !reaches<P>(Irq::overrun);
        }());
        done();
        ok = stage(c, answering(c), 2) && H::enable();
        load<H>(End::host, d, 2);
        b = {};
        go(b, c, 2);
        bench.verdict("UDRIE: up for an under-run, down once it is cleared", b.ran && reaches<P>(Irq::underrun) && [] {
            P::clear(Flag::underrun);
            return !reaches<P>(Irq::underrun);
        }());
        done();
        Config host = summed(sums[0]);
        k = answering(host);
        host.crc_tx_ones = true;
        b = burst(host, k, 2);
        bench.verdict("CRCEIE: up for a wrong checksum", b.ran && reaches<P>(Irq::crc_error));
        done();
        H::reset();
        P::reset();
        ok = H::configure({.nss = SpiV5Nss::hardware_input});
        ClientNss::output(false);   // the select given by the wire's other end, as in letter e
        HostNss::function(Desk::host_pins.nss.function);
        settle();
        bench.verdict("MODFIE: up for a mode fault, with SPE down", ok && reaches<H>(Irq::mode_fault));
        HostNss::release();
        ClientNss::release();
        H::reset();

        Config t = calling(Rate::div64);
        t.format = SpiFrameFormat::ti;
        k = answering(t);
        k.bits = Size::bits16;
        (void)H::configure(t);
        HostNss::function(Desk::host_pins.nss.function, {.speed = Desk::host_pins.speed});
        ClientNss::function(Desk::client_pins.nss.function);
        b = burst(t, k, 4);
        bench.verdict("TIFREIE: up for a misplaced pulse", b.ran && reaches<P>(Irq::ti_frame_error));
        done();
        quiet();
    }

    // =============================================================================
    // o - a counted run
    // =============================================================================

    static void counted() {
        auto& bench = Desk::bench;
        quiet();
        const Config c = calling();
        const Size d = c.bits;

        // More written than counted: what is past TSIZE goes nowhere (58.4.9).
        bool ok = stage(c, answering(c), 3);
        load<P>(End::client, d, 5);
        (void)H::enable();
        const bool counts = H::remaining() == 3u && P::remaining() == 3u && (H::status() & Sr::txtf) == 0u;
        load<H>(End::host, d, 5);
        // Three frames in a FIFO of eight places or more: TXP is the room
        // (58.11.6), and the count does not take it down.
        const bool filled = (H::status() & (Sr::txtf | Sr::txp)) == (Sr::txtf | Sr::txp);
        Burst b;
        go(b, c, 3);
        b.answered = unload<H>(d, b.at_host);
        b.heard = unload<P>(d, b.at_client);
        bench.verdict("five frames written to a run of three: three cross, exact", ok && exact(b, d, 3));
        bench.verdict("CTSIZE is the count, TXTF rises with the last frame written and TXP goes on saying there is room", counts && filled);
        const uint32_t end = Sr::eot | Sr::txc;
        bench.verdict("after it EOT, TXC and TXTF stand, CSTART is down and CTSIZE is 0",
                      (b.host_flags & (end | Sr::txtf)) == (end | Sr::txtf) && !H::started() && H::remaining() == 0u);
        H::disable();
        const bool rested = (H::status() & Sr::txc) != 0u;
        // SPE by hand, and the last run's TXTF under it: the FIFO is shut.
        H::regs().CR1 = H::regs().CR1 | Cr1::spe;
        const uint32_t again = H::status();
        load<H>(End::host, d, 3);
        H::start();
        // Three frames, the five periods ahead of them and one of CPHA = 0's
        // last edge are four frames' time at most, and this is twice that.
        const bool stuck = !until<H>(Sr::eot, 8u * frame_cycles(d, c.clock)) && H::started() && H::remaining() == 3u;
        bench.verdict("SPE raised again: EOT and TXC gone, TXTF left, and under it three frames written never leave",
                      rested && (again & end) == 0u && (again & Sr::txtf) != 0u && stuck);
        done();
        ok = H::enable() && (H::status() & Sr::txtf) == 0u && P::enable() && (P::status() & Sr::txtf) == 0u;
        load<P>(End::client, d, 3);
        load<H>(End::host, d, 3);
        b = {};
        go(b, c, 3);
        b.answered = unload<H>(d, b.at_host);
        b.heard = unload<P>(d, b.at_client);
        bench.verdict("enable() clears TXTF at both ends: the next run is exact", ok && exact(b, d, 3));
        done();

        // The FIFOs' depth: at packets of one frame TXP stands until the last
        // place is taken; at packets of four it falls with less than four free.
        for (const uint8_t packet : {1, 4}) {
            Config p = c;
            p.fifo_threshold = packet;
            const uint8_t full = depth(d);
            ok = stage(p, answering(p), 0) && H::enable();
            uint8_t taken = 0;
            while (taken < full && (H::status() & Sr::txp) != 0u) {
                put<H>(d, word(End::host, taken, d));
                ++taken;
            }
            const bool shut = (H::status() & Sr::txp) == 0u;
            done();
            bench.verdict(packet == 1u ? "packets of one: TXP until the FIFO is full"
                                       : "packets of four: TXP until less than four places are left",
                          ok && shut && taken == full - packet + 1u);

            // And RXP, with the levels under it: six frames, then four read.
            ok = stage(p, answering(p), 0);
            load<P>(End::client, d, 6);
            (void)H::enable();
            load<H>(End::host, d, 6);
            H::start();
            ok = until<H>(Sr::rxwne, patience(6, d, c.clock)) && ok;
            pause(3u * frame_cycles(d, c.clock) + us(1));
            const uint32_t six = P::status();
            const uint8_t hint = P::rx_frames_hint();
            for (uint8_t i = 0; i < 4u; ++i) {
                ok = P::read8() == word(End::host, i, d) && ok;
            }
            const uint32_t two = P::status();
            const uint8_t rest = P::rx_frames_hint();
            H::suspend();
            (void)until<H>(Sr::susp, patience(1, d, c.clock));
            done();
            bench.verdict(packet == 1u ? "packets of one: RXP while a frame stands"
                                       : "packets of four: RXP for six frames, not for two",
                          ok && (six & Sr::rxp) != 0u && ((two & Sr::rxp) != 0u) == (packet == 1u));
            bench.verdict("RXWNE with a whole word there, RXPLVL the frames past it",
                          (six & Sr::rxwne) != 0u && Sr::rxplvl.in(six) == 2u && hint == 4u && (two & Sr::rxwne) == 0u &&
                              rest == 2u);
        }

        // An odd count under packets of four: EOT brings the last one.
        Config p = c;
        p.fifo_threshold = 4;
        ok = stage(p, answering(p), 6);
        load<P>(End::client, d, 6);
        (void)H::enable();
        load<H>(End::host, d, 6);
        b = {};
        go(b, p, 6);
        for (uint8_t i = 0; i < 6u; ++i) {
            b.at_client[i] = P::read8();
            b.at_host[i] = H::read8();
        }
        b.heard = b.answered = 6;
        const bool dry = P::read8() == 0u && H::read8() == 0u;   // 58.4.9: "read as zero"
        done();
        bench.verdict("six frames under packets of four: all there at EOT, and past them zeros", ok && exact(b, d, 6) && dry);
        const Config one = calling();
        const Long longer = carry(one, answering(one), 300);
        done();
        bench.verdict("three hundred frames in one count, exact", longer.ran && longer.exact);
        quiet();
    }

    // =============================================================================
    // p - the under-run
    // =============================================================================

    static void underrun() {
        auto& bench = Desk::bench;
        quiet();
        for (const SpiV5Underrun way : {SpiV5Underrun::pattern, SpiV5Underrun::repeat}) {
            const Config c = calling();
            const Size d = c.bits;
            Config k = answering(c);
            k.underrun = way;
            k.underrun_pattern = 0xB2;
            // Two answers for six frames. The third frame's is the block's own
            // accident (58.5.2, figure 826), or the frame received before; then
            // the pattern, or the frames received, each one frame behind.
            bool ok = stage(c, k, 6);
            load<P>(End::client, d, 2);
            (void)H::enable();
            load<H>(End::host, d, 6);
            Burst b;
            go(b, c, 6);
            b.answered = unload<H>(d, b.at_host);
            b.heard = unload<P>(d, b.at_client);
            ok = ok && b.ran && (b.client_flags & Sr::udr) != 0u && b.answered == 6u &&
                 right("the client's", End::host, d, b.at_client, b.heard, 6);
            for (uint8_t i = 0; i < 6u; ++i) {
                const uint32_t due = i < 2u                                ? word(End::client, i, d)
                                     : way == SpiV5Underrun::pattern ? 0xB2u
                                                                           : word(End::host, i - 1u, d);
                const bool accident = i == 2u && way == SpiV5Underrun::pattern;
                if (accident) {
                    say("the accidental frame: ", hex(b.at_host[i]));
                } else if (b.at_host[i] != due) {
                    differs("the host's", i, d, b.at_host[i], due);
                    ok = false;
                }
            }
            bench.verdict(way == SpiV5Underrun::pattern ? "two answers for six frames: UDR, and UDRDR's pattern from the second lost"
                                                        : "two answers for six frames: UDR, and the host's own frames, one behind",
                          ok);
            P::clear(Flag::underrun);
            const bool cleared = (P::status() & Sr::udr) == 0u;
            done();
            const Burst next = burst(c, k, 4);
            done();
            bench.verdict("UDR cleared, the next window's answers are the FIFO's", cleared && exact(next, d, 4));
        }
        quiet();
    }

    // =============================================================================
    // q - RDY
    // =============================================================================

    static void ready() {
        auto& bench = Desk::bench;
        quiet();
        if constexpr (!spi_pin_named(Desk::host_ready)) {
            bench.skip_rest("this desk names no RDY pad for the host");
        } else {
            using Ready = typename C::template Pad<Desk::host_ready>;
            static_assert(Waiting::has_ready && !Host::has_ready);
            // The level comes from the wire's other end, the client's pad as a
            // plain output, or without the wire from the pad's own pull: a board
            // may hold the pad with a part of its own, stronger than the pull.
            const auto stands = [](bool level) {
                if constexpr (Desk::ready_wired) {
                    C::template Pad<Desk::client_ready>::output(level);
                } else {
                    Ready::function(Desk::host_ready.function, {.pull = level ? C::PinPull::up : C::PinPull::down});
                }
                settle();
                return Ready::read() == level;
            };
            HostNss::output(true);
            DcPad::output(true);
            for (const bool low : {false, true}) {
                constexpr uint32_t least = 300;
                const char* const way = low ? "RDY active low: " : "RDY active high: ";
                bool ok = Waiting::init(Desk::clock, {.ready_wait_min_us = least, .ready_active_low = low});
                auto r = request<Waiting>(shapes[0], SpiMode::mode0, Size::bits8, 6, Desk::fastest, SpiEngine::polled);
                if (stands(low) || Desk::ready_wired) {
                    ok = Ready::read() == low && ok;
                    const uint32_t t0 = Desk::cycles();
                    const SpiStart a = Waiting::start(r);
                    const uint32_t took = Desk::cycles() - t0;
                    bench.verdict(way, "a client that never says ready: spi_stalled, after the wait and no sooner",
                                  ok && a.ended && a.status == spi_stalled && took >= us(least) && lines_high());
                } else {
                    bench.skip("a client that never says ready: the board holds the pad against its pull");
                }
                if (stands(!low) || Desk::ready_wired) {
                    bench.verdict(way, "a pad that reads ready lets the request go",
                                  Ready::read() != low && Waiting::start(r).status == spi_ok);
                } else {
                    bench.skip("a pad that reads ready: the board holds the pad against its pull");
                }
                r.bits = Size::bits7;
                bench.verdict("frames under eight bits: refused (58.11.4)", Waiting::start(r).status == spi_rejected);
                Waiting::release();
            }
            bench.verdict("init() refuses a wait past 0x7FFF'FFFF polls",
                          !Waiting::init(Desk::clock, {.ready_wait_min_us = 0x7FFF'FFFFu / us(1) + 1u}));
            if constexpr (!Desk::ready_wired) {
                bench.skip_rest("no wire joins the two RDY pads on this desk");
            } else {
                C::template Pad<Desk::client_ready>::release();
                ready_pair();
                sleeping_client();
            }
            Ready::release();
            quiet();
        }
    }
    /// The two RDY pads joined: a client that reads only after a while holds
    /// the host, and no frame is lost or late. The host is told in time only
    /// because the client says so before its FIFOs are at their ends.
    static void ready_pair() {
        auto& bench = Desk::bench;
        using Ready = typename C::template Pad<Desk::host_ready>;
        static_assert(Saying::has_ready);
        for (const bool low : {false, true}) {
            bring_up<H>();
            Config c = calling();
            c.ready = true;
            c.ready_active_low = low;
            const Size d = c.bits;
            constexpr uint16_t n = 40;
            bool ok = H::configure(c) && H::size(n);
            wires();
            Ready::function(Desk::host_ready.function, {.pull = low ? C::PinPull::up : C::PinPull::down});
            ok = Saying::init(Desk::clock, {.nss = SpiV5Nss::software, .ready_active_low = low}) && ok;
            Saying::select(true);
            settle();
            // With SPE down the pad may be driven by nobody: an active-high RDY
            // is then low by the pull and by any part of the board that holds it
            // to ground, an active-low one is said and not judged.
            const bool closed = Ready::read() == low;
            const bool shut = closed || low;
            ok = Saying::arm(n) && ok;
            settle();
            const bool hungry = Ready::read() == low;   // nothing to answer with
            uint16_t said = 0;
            while (said < n && Saying::writable()) {
                Saying::write(word(End::client, said++, d));
            }
            settle();
            const bool fed = Ready::read() != low;
            (void)H::enable();
            uint16_t sent = 0;
            uint16_t back = 0;
            uint16_t heard = 0;
            const auto host_turn = [&] {
                if (sent < n && (H::status() & Sr::txp) != 0u) {
                    put<H>(d, word(End::host, sent++, d));
                }
                if ((H::status() & Sr::rxp) != 0u) {
                    ok = get<H>(d) == word(End::client, back, d) && ok;
                    ++back;
                }
                return back == n;
            };
            H::start();
            // The client asleep: the host runs until it is told, and stands.
            const uint32_t still = patience(depth(d), d, c.clock);
            (void)wait(host_turn, still);
            const uint16_t held = back;
            const bool stands = held < depth(d) && (P::status() & Flag::errors) == 0u && Ready::read() == low;
            const auto both = [&] {
                const bool over = host_turn();
                if (said < n && Saying::writable()) {
                    Saying::write(word(End::client, said++, d));
                }
                if (heard < n) {
                    if (const auto v = Saying::poll()) {
                        ok = *v == word(End::host, heard, d) && ok;
                        ++heard;
                    }
                }
                return over && heard == n;
            };
            ok = wait(both, still + 400u * n * turn()) && at_rest(c) && ok;
            const bool clean = ((H::status() | P::status()) & Flag::errors) == 0u;
            done();
            say("before arm() the pad read not ready: ", closed, "; the host stood with ", held, " frames back");
            bench.verdict(low ? "RDY low: " : "RDY high: ", "not ready without an answer to give, ready with a FIFO of them",
                          shut && hungry && fed);
            bench.verdict(low ? "RDY low: " : "RDY high: ", "a client asleep stops the host before a frame is lost", stands);
            bench.verdict(low ? "RDY low: " : "RDY high: ", "awake, the forty frames cross, exact", ok && clean);
        }
        Saying::release();
    }

    // The host task, polled and on the engines, against a client that lives in
    // its interrupt and stops for a while in the middle of the run. The time of
    // its sleep is the block's own: a third instance, its SCK on a pad that goes
    // nowhere (a host with no SCK pad never sees EOT), clocks its FIFO's worth
    // of bits three times at the link's rate, and each time its EOT
    // interrupt notes how far the link has come. Two such laps are the time in
    // which a host that does not wait fills the sleeping client's receive FIFO,
    // so by the second the wire must stand, and at the third it must not have
    // moved. The run is longer by more than the FIFO than what the client reads
    // before it sleeps, so a host that waits cannot end before it wakes, and
    // one that does not loses frames.

    static constexpr uint16_t awake_for = 24;
    static constexpr uint16_t crossing = 64;
    static_assert(crossing <= longest && crossing > awake_for + 16u + 1u);
    struct Dozer {
        volatile bool live = false;
        volatile uint16_t heard = 0;
        uint16_t sent = 0;
        volatile uint8_t laps = 0;
        std::array<volatile uint16_t, 3> left{};   ///< the client's frames to come, lap by lap
        std::array<uint8_t, crossing> frame{};
    };

    /// The client's vector: eight-bit frames, an answer written for each read.
    static void doze() {
        while (dozer_.heard < crossing && (P::status() & Sr::rxp) != 0u) {
            dozer_.frame[dozer_.heard] = P::read8();
            dozer_.heard = static_cast<uint16_t>(dozer_.heard + 1u);
            if (dozer_.sent < crossing) {
                P::write8(static_cast<uint8_t>(word(End::client, dozer_.sent, Size::bits8)));
                dozer_.sent = static_cast<uint16_t>(dozer_.sent + 1u);
            }
            if (dozer_.heard == awake_for) {
                C::Interrupts::disable(P::irq());
                if constexpr (Desk::ready_wired) {
                    lap();
                }
                return;
            }
        }
    }
    /// One FIFO of the spare instance's on its way, to nowhere.
    static void lap() {
        using W = SpiV5<C, Desk::spare>;
        constexpr uint8_t n = W::fifo_bytes / (W::max_bits / 8u);
        W::disable();
        W::clear(Flag::clearable);
        (void)W::size(n);
        (void)W::enable();
        for (uint8_t i = 0; i < n; ++i) {
            put<W>(size_of(W::max_bits), 0);
        }
        W::start();
    }
    static void lap_over() {
        using W = SpiV5<C, Desk::spare>;
        if ((W::status() & Sr::eot) == 0u) {
            return;
        }
        dozer_.left[dozer_.laps] = P::remaining();
        dozer_.laps = static_cast<uint8_t>(dozer_.laps + 1u);
        if (dozer_.laps < dozer_.left.size()) {
            lap();
        } else {
            W::disable();   // EOT falls with it
            C::Interrupts::enable(P::irq());
        }
    }

    struct Crossing {
        bool set_up = false;
        bool over = false;         ///< the request ended, spi_ok
        bool slept = false;        ///< through the three laps
        bool stood = false;        ///< the wire did not move from the second to the third, frames still to come
        bool exact = false;        ///< every frame, both ways
        uint32_t flags = 0;        ///< the client's errors
    };
    template <typename Task>
    static Crossing cross(SpiEngine engine, const typename Task::Config& cfg, bool low, Rate clock) {
        using W = SpiV5<C, Desk::spare>;
        static_assert(2u * W::fifo_bytes >= P::fifo_bytes, "two laps fill the client's receive FIFO");
        static_assert(C::template pad_carries<Desk::spare>(SpiV5Signal::sck, Desk::spare_sck));
        using Sck = typename C::template Pad<Desk::spare_sck>;
        Crossing x;
        bring_up<W>();
        Sck::function(Desk::spare_sck.function);
        // CPHA = 1: EOT comes with the last edge, and a lap may end there.
        x.set_up = W::configure(calling(clock, size_of(W::max_bits), SpiMode::mode1));
        W::interrupts(Irq::eot, true);
        C::Interrupts::enable(W::irq());
        HostNss::output(true);
        DcPad::output(true);
        x.set_up = Task::init(Desk::clock, cfg) && x.set_up;
        const auto r = request<Task>(shapes[0], SpiMode::mode0, Size::bits8, crossing, clock, engine);
        Task::prime(SpiMode::mode0, clock, Size::bits8);
        dozer_ = {};
        x.set_up = Saying::init(Desk::clock, {.ready_active_low = low}) && Saying::arm(crossing) && x.set_up;
        while (Saying::writable() && dozer_.sent < crossing) {
            Saying::write(word(End::client, dozer_.sent, Size::bits8));
            dozer_.sent = static_cast<uint16_t>(dozer_.sent + 1u);
        }
        dozer_.live = true;
        ends_ = 0;
        waiting_ = Task::has_ready;
        P::interrupts(Irq::rxp, true);
        C::Interrupts::enable(P::irq());
        const uint32_t limit = patience(4u * crossing, Size::bits8, clock);
        const SpiStart a = Task::start(r);
        x.over = (a.ended ? a.status == spi_ok : wait([] { return ends_ != 0u; }, limit)) && Task::status() == spi_ok;
        x.slept = wait([] { return dozer_.laps == dozer_.left.size(); }, limit);
        x.exact = wait([] { return dozer_.heard == crossing; }, patience(crossing, Size::bits8, clock));
        x.flags = P::status() & Flag::errors;
        C::Interrupts::disable(P::irq());
        C::Interrupts::disable(W::irq());
        dozer_.live = false;
        waiting_ = false;
        x.stood = dozer_.left[1] == dozer_.left[2] && dozer_.left[2] != 0u;
        for (uint16_t i = 0; x.exact && i < crossing; ++i) {
            x.exact = dozer_.frame[i] == static_cast<uint8_t>(word(End::host, i, Size::bits8)) &&
                      in_[i] == static_cast<uint8_t>(word(End::client, i, Size::bits8));
        }
        say("heard ", static_cast<uint16_t>(dozer_.heard), " of ", crossing, ", asleep from ", awake_for, ", to come ",
            static_cast<uint16_t>(dozer_.left[0]), " ", static_cast<uint16_t>(dozer_.left[1]), " ",
            static_cast<uint16_t>(dozer_.left[2]), ", client SR ", hex(x.flags), ", status ", Task::status());
        Sck::release();
        W::reset();
        W::bus_clock(false);
        Task::release();
        Saying::release();
        return x;
    }
    static bool waits(const Crossing& x) {
        return x.set_up && x.over && x.slept && x.stood && x.exact && x.flags == 0u;
    }
    static bool loses(const Crossing& x) {
        return x.set_up && x.over && x.slept && !x.stood && !x.exact && (x.flags & Sr::ovr) != 0u;
    }
    static void sleeping_client() {
        auto& bench = Desk::bench;
        const auto clock = tempo();
        if (!clock) {
            bench.skip("this core is too slow for a client in an interrupt, even at kernel/256");
            return;
        }
        // Polled, the wait it is given covers the sleep: the three laps, and as
        // much again for what the core puts between them.
        const uint32_t sleep = 3u * core_cycles(static_cast<uint64_t>(H::fifo_bytes) * 8u * spi_division(*clock));
        const uint32_t wait_us = 2u * sleep / us(1) + 100u;
        for (const bool low : {false, true}) {
            const char* const way = low ? "RDY low, a client that sleeps mid-run, " : "RDY high, a client that sleeps mid-run, ";
            bench.verdict(way, "a polled host: the wire stands until it wakes, every frame exact, no OVR and no UDR",
                          waits(cross<Waiting>(SpiEngine::polled, {.ready_wait_min_us = wait_us, .ready_active_low = low},
                                               low, *clock)));
            if constexpr (engines) {
                bench.verdict(way, "a host on the engines: the same",
                              waits(cross<DmaWaiting>(SpiEngine::dma, {.ready_active_low = low}, low, *clock)));
            }
        }
        bench.verdict("the control, the same sleep and a host with no RDY, polled: frames lost, OVR at the client",
                      loses(cross<Host>(SpiEngine::polled, {}, false, *clock)));
        if constexpr (engines) {
            bench.verdict("the control on the engines: the same",
                          loses(cross<DmaHost>(SpiEngine::dma, {}, false, *clock)));
        }
    }

    // =============================================================================
    // r - MASRX
    // =============================================================================

    static void self_suspend() {
        auto& bench = Desk::bench;
        quiet();
        const uint8_t full = depth(Size::bits8);
        const uint16_t n = static_cast<uint16_t>(full + 4u);
        for (const bool on : {true, false}) {
            Config c = calling();
            c.receive_suspend = on;
            c.communication = SpiV5Communication::receive_only;
            const Size d = c.bits;
            Config k = answering(calling());
            bool ok = stage(c, k, n);
            uint16_t said = 0;
            (void)H::enable();
            load<P>(End::client, d, full);
            said = full;
            H::start();
            const uint32_t awaited = on ? Sr::susp.mask : Sr::ovr.mask;
            // The client is fed while the host's FIFO fills, unread.
            ok = wait(
                     [&] {
                         if (said < n && (P::status() & Sr::txp) != 0u) {
                             put<P>(d, word(End::client, said++, d));
                         }
                         return (H::status() & awaited) != 0u;
                     },
                     patience(n, d, c.clock)) &&
                 ok;
            const uint32_t stood = H::status();
            Frames in{};
            const uint8_t held = unload<H>(d, in);
            ok = right("the host's", End::client, d, in, held, full) && ok;
            if (on) {
                // 58.11.1: the run goes on once SUSP is cleared, CSTART up all
                // the while; and not by the reading alone (measured).
                settle();
                const bool stands = (H::status() & (Sr::susp | Sr::rxp)) == Sr::susp.mask && H::started();
                while (said < n && (P::status() & Sr::txp) != 0u) {
                    put<P>(d, word(End::client, said++, d));
                }
                H::clear(Flag::suspended);
                ok = until<H>(Sr::eot, patience(n, d, c.clock)) && at_rest(c) && ok;
                bool tail = true;
                for (uint16_t i = full; i < n; ++i) {
                    tail = get<H>(d) == word(End::client, i, d) && tail;
                }
                bench.verdict("MASRX: a full receive FIFO suspends the host, and nothing is lost",
                              ok && (stood & Sr::ovr) == 0u);
                bench.verdict("it stands until SUSP is cleared, then ends its count, exact",
                              stands && tail && (H::status() & Sr::ovr) == 0u);
            } else {
                (void)until<H>(Sr::eot, patience(n, d, c.clock));
                (void)at_rest(c);
                bench.verdict("without it the same run overruns", ok && (stood & Sr::ovr) != 0u);
            }
            done();
        }
        quiet();
    }

    // =============================================================================
    // s - a request on the engines cut short
    // =============================================================================

    static void cut_short() {
        auto& bench = Desk::bench;
        if constexpr (!engines) {
            bench.skip_rest("this desk names no DMA engines");
        } else {
            quiet();
            const auto clock = tempo();
            if (!clock) {
                bench.skip_rest("this core is too slow for a client in an interrupt, even at kernel/256");
                return;
            }
            HostNss::output(true);
            DcPad::output(true);
            const auto next = [&] {
                return transact<DmaHost>(shapes[0], SpiMode::mode0, Size::bits8, 9, *clock, SpiEngine::dma) &&
                       transact<DmaHost>(shapes[4], SpiMode::mode3, Size::bits16, 5, *clock, SpiEngine::polled);
            };
            // A block with no clock under it hangs, and recover() is the way out.
            (void)DmaHost::init(Desk::clock);
            const auto r = request<DmaHost>(shapes[0], SpiMode::mode0, Size::bits8, 40, *clock, SpiEngine::dma);
            ends_ = 0;
            kernel_off(true);
            const bool away = !DmaHost::start(r).ended;
            pause(patience(4, Size::bits8, *clock));
            const bool hangs = ends_ == 0u && !HostNss::read() && DmaHost::prepare(Desk::Clock::hz) == ClockReady::busy;
            kernel_off(false);
            const bool back = DmaHost::recover();
            settle();
            bench.verdict("a request whose clock stands still never ends; recover() lets its lines go",
                          away && hangs && back && ends_ == 0u && lines_high());
            bench.verdict("and the next ones are exact, on the engines and in the loop", next());

            // In the middle of a frame.
            for (const bool failed : {false, true}) {
                ends_ = 0;
                bool ok = !DmaHost::start(r).ended;
                pause(5u * frame_cycles(Size::bits8, *clock) + frame_cycles(Size::bits8, *clock) / 2u);
                bool lost = !failed;
                if (failed) {
                    ok = DmaHost::fail_over(Desk::Clock::hz) && ok;
                    lost = DmaHost::clock_lost() && !DmaHost::clock_lost();
                } else {
                    ok = DmaHost::recover() && ok;
                }
                settle();
                ok = ok && lost && ends_ == 0u && lines_high();
                bench.verdict(failed ? "fail_over() under a request: told once by clock_lost(), its lines let go, the next exact"
                                     : "recover() under a request: its lines let go, no end told, the next exact",
                              ok && next());
            }
            ends_ = 0;
            (void)DmaHost::start(r);
            DmaHost::release();
            settle();
            const bool quiet_end = ends_ == 0u && lines_high() && !H::bus_clock();
            bench.verdict("release() under a request, and init() again: the next exact",
                          quiet_end && DmaHost::init(Desk::clock) && next());

            // The channels are the host's alone; one left running by somebody
            // else is met at the launch where the engine tells: refused where
            // nothing has moved, a fault where a command has gone.
            alignas(4) static std::array<uint8_t, 64> elsewhere{};
            const auto occupy = [] { return Desk::HostRx::start(std::span<uint8_t>(elsewhere)); };
            (void)DmaHost::recover();
            if (occupy() && !occupy()) {
                const auto met = [&](const Shape& s, uint8_t due) {
                    const auto q = request<DmaHost>(s, SpiMode::mode0, Size::bits8, 4, *clock, SpiEngine::dma);
                    const SpiStart a = DmaHost::start(q);
                    return a.ended && a.status == due && DmaHost::status() == due && lines_high();
                };
                const bool before = met(shapes[0], spi_rejected);
                bench.verdict("a receive channel left running: refused, and a fault after a command",
                              before && occupy() && met(shapes[4], spi_dma_fault));
            } else {
                say("this engine starts over a block of its own that runs: nothing to refuse");
            }
            (void)DmaHost::recover();
            bench.verdict("and recover() makes the host whole", next());
            DmaHost::release();
            Client::release();
            quiet();
        }
    }

    // =============================================================================
    // t - the client's verbs
    // =============================================================================

    static void client_verbs() {
        auto& bench = Desk::bench;
        quiet();
        HostNss::output(true);
        const Config c = calling();
        (void)H::configure(c);
        wires();

        const auto window = [&](Size d, uint8_t n) {
            Config h = calling(Desk::fastest, d);
            H::disable();
            bool ok = H::configure(h) && H::size(n);
            ok = Client::init(Desk::clock, {.bits = d}) && Client::bits() == d && !Client::selected() && ok;
            ok = Client::arm(n) && Client::writable() && !Client::ended() && !Client::poll() && ok;
            for (uint8_t i = 0; i < n; ++i) {
                Client::write(word(End::client, i, d));
            }
            ok = ok && (n < depth(d) || !Client::writable());
            HostNss::clear();
            settle();
            ok = Client::selected() && ok;
            (void)H::enable();
            load<H>(End::host, d, n);
            Burst b;
            go(b, h, n);
            b.answered = unload<H>(d, b.at_host);
            ok = Client::ended() && !Client::overrun() && !Client::underrun() && !Client::crc_error() && ok;
            if (width(d) <= 16u) {
                ok = Client::standing() == P::rx_frames_hint() && ok;
            }
            const auto first = Client::poll();
            b.at_client[0] = first.value_or(~word(End::host, 0, d));
            for (uint8_t i = 1; i < n; ++i) {
                b.at_client[i] = Client::read();
            }
            b.heard = n;
            ok = ok && !Client::poll();
            H::disable();
            HostNss::set();
            settle();
            Client::clear(Flag::eot);
            return exact(b, d, n) && !Client::ended() && !Client::selected() && ok;
        };
        bench.verdict("arm(), write(), poll() and read(): bytes", window(Size::bits8, depth(Size::bits8)));
        bench.verdict("arm(), write(), poll() and read(): half-words", window(Size::bits16, 3));
        if constexpr (H::max_bits == 32u) {
            bench.verdict("arm(), write(), poll() and read(): words", window(Size::bits24, 3) && window(Size::bits32, 4));
        }

        // A window armed over one half used starts clean.
        (void)Client::init(Desk::clock, {});
        (void)Client::arm(8);
        Client::write(0x11);
        Client::write(0x22);
        bench.verdict("arm() again: the answers of the window before are gone", [&] {
            bool ok = Client::arm(2);
            Client::write(word(End::client, 0, Size::bits8));
            Client::write(word(End::client, 1, Size::bits8));
            H::disable();
            ok = H::configure(c) && H::size(2) && H::enable() && ok;
            HostNss::clear();
            settle();
            load<H>(End::host, Size::bits8, 2);
            Burst b;
            go(b, c, 2);
            b.answered = unload<H>(c.bits, b.at_host);
            b.heard = unload<P>(c.bits, b.at_client);
            HostNss::set();
            done();
            return ok && exact(b, c.bits, 2);
        }());

        // The software select, and its two levels.
        bool soft = true;
        for (const bool high : {false, true}) {
            (void)Client::init(Desk::clock, {.nss = SpiV5Nss::software, .nss_active_high = high});
            const auto level = [] { return (P::regs().CR1 & Cr1::ssi) != 0u; };
            soft = soft && level() != high;   // init() leaves it inactive
            Client::select(true);
            soft = soft && level() == high;
            Client::select(false);
            soft = soft && level() != high;
        }
        bench.verdict("select(): SSI at the level SSIOP calls active, and back", soft);

        // The pull that holds an undriven select inactive. A resistor on the
        // wire is stronger than any pad's: the pad alone is asked first whether
        // its pull reaches the level, and where it does not there is nothing of
        // the driver's to judge.
        HostNss::release();
        for (const bool high : {false, true}) {
            ClientNss::function(Desk::client_pins.nss.function, {.pull = high ? C::PinPull::down : C::PinPull::up});
            settle();
            const bool reached = ClientNss::read() == !high;
            ClientNss::release();
            if (!reached) {
                bench.skip(high ? "a select nobody drives, active high: something on the wire holds it up"
                                : "a select nobody drives, active low: something on the wire holds it down");
                continue;
            }
            (void)Client::init(Desk::clock, {.nss_active_high = high});
            settle();
            bench.verdict(high ? "a select nobody drives reads inactive, active high"
                               : "a select nobody drives reads inactive, active low",
                          ClientNss::read() == !high && !Client::selected());
        }
        HostNss::output(true);

        // The answer line, kept off and opened. The host's pull shows a line
        // nobody drives; the client's first bit is a zero.
        (void)Client::init(Desk::clock, {.drive_output = false});
        HostMiso::function(Desk::host_pins.miso.function, {.pull = C::PinPull::up});
        (void)Client::arm(1);
        Client::write(0x00);
        HostNss::clear();
        settle();
        const bool dark = HostMiso::read();
        Client::drive_output(true);
        settle();
        const bool lit = !HostMiso::read();
        Client::drive_output(false);
        settle();
        bench.verdict("drive_output(): the line let go, driven, and let go again", dark && lit && HostMiso::read());
        HostNss::set();

        // The checksum through the client's own configuration, and its refusal
        // of a count that cannot carry one.
        const Config sum = summed(sums[0]);
        (void)Client::init(Desk::clock, {.crc = true, .crc_bits = 8, .crc_polynomial = sum.crc_polynomial});
        const bool refuses_count = !Client::arm(0xFFFF);
        H::disable();
        bool ok = H::configure(sum) && H::size(3) && Client::arm(3);
        for (uint8_t i = 0; i < 3u; ++i) {
            Client::write(word(End::client, i, sum.bits));
        }
        HostNss::clear();
        settle();
        (void)H::enable();
        load<H>(End::host, sum.bits, 3);
        Burst b;
        go(b, sum, 3);
        b.answered = unload<H>(sum.bits, b.at_host);
        b.heard = unload<P>(sum.bits, b.at_client);
        HostNss::set();
        done();
        bench.verdict("a client with the checksum: exact, no error, and 65535 frames refused",
                      ok && refuses_count && exact(b, sum.bits, 3) && !Client::crc_error());
        bench.verdict("init() refuses a configuration the chapter forbids",
                      !Client::init(Desk::clock, {.crc = true, .crc_bits = 12, .crc_polynomial = 0x107}));
        // isr() hands back what is raised and enabled.
        (void)Client::init(Desk::clock, {});
        (void)Client::arm(4);
        const bool nothing = Client::isr() == 0u;
        P::interrupts(Irq::txp, true);
        bench.verdict("isr(): the flags raised and enabled", nothing && Client::isr() == Sr::txp.mask);
        Client::release();
        bench.verdict("release(): the gate closed", !P::bus_clock());
        quiet();
    }

    // =============================================================================
    // u - the kernel clock
    // =============================================================================

    static void kernel_clocks() {
        auto& bench = Desk::bench;
        quiet();
        // None: nothing is clocked, and a run begun waits for the clock.
        const Config c = calling();
        bool ok = stage(c, answering(c), 3);
        load<P>(End::client, c.bits, 3);
        (void)H::enable();
        load<H>(End::host, c.bits, 3);
        kernel_off(true);
        H::start();
        const bool nothing = !until<H>(Sr::eot, patience(3, c.bits, c.clock));
        kernel_off(false);
        Burst b;
        b.ran = until<H>(Sr::eot, patience(3, c.bits, c.clock)) && at_rest(c);
        b.host_flags = H::status();
        b.client_flags = P::status();
        b.answered = unload<H>(c.bits, b.at_host);
        b.heard = unload<P>(c.bits, b.at_client);
        done();
        bench.verdict("no kernel clock: no frame; the clock back, the run goes on, exact", ok && nothing && exact(b, c.bits, 3));
        if constexpr (requires { Desk::divert_kernel(true); }) {
            Desk::divert_kernel(true);
            const bool host_no = !Host::init(Desk::clock);
            const bool client_no = !Client::init(Desk::clock);
            Desk::divert_kernel(false);
            bench.verdict("a selector ahead of the block's moved off its source: init() says no at both ends", host_no && client_no);
            bench.verdict("and yes at both once it is back", Host::init(Desk::clock) && Client::init(Desk::clock));
            Host::release();
            Client::release();
        } else {
            bench.skip("this desk moves no selector ahead of the block's");
        }
        second_source();
    }
    static void second_source() {
        auto& bench = Desk::bench;
        quiet();
        static constexpr auto other = Desk::second_kernel;
        if constexpr (other == C::kernel_default) {
            bench.skip("this desk's clock runs no second source for the SPI");
        } else {
            using Fed = SpiV5Host<C, Desk::host, Desk::host_pins, typename C::NoEngine, typename C::NoEngine, other>;
            constexpr uint32_t hz = C::template kernel_hz<typename Desk::Clock, Desk::host>(other);
            HostNss::output(true);
            DcPad::output(true);
            bool ok = Fed::init(Desk::clock) && Fed::reference_hz() == hz &&
                 H::kernel_clock() == C::template kernel_code<Desk::host>(other);
            // The same request, a frame long and a FIFO long, at a rate slow
            // enough to be the wire's: by the difference SCK is the source's.
            const auto lasts = [](uint16_t n) {
                const auto r = request<Fed>(shapes[1], SpiMode::mode0, Size::bits8, n, Rate::div128, SpiEngine::polled);
                Fed::prime(SpiMode::mode0, Rate::div128);
                const uint32_t t0 = Desk::cycles();
                (void)Fed::start(r);
                return Desk::cycles() - t0;
            };
            const uint32_t two = lasts(2);
            const uint32_t eight = lasts(8);
            const uint32_t due = static_cast<uint32_t>(6ull * 8u * 128u * Desk::Clock::hz / hz);
            const uint32_t slack = 4u * turn() + due / 1000u * Desk::kernel_permille + 1u;
            if (eight - two + slack < due || eight - two > due + slack) {
                say("six frames took ", eight - two, " cycles for ", due, ", give or take ", slack);
                ok = false;
            }
            bench.verdict("a host on a second source: its code selected, its rate on the wire", ok);
            Fed::release();
        }
        quiet();
    }

    // =============================================================================
    // v - the wire's end
    // =============================================================================
    // EOT comes with the last sample, half a period before the last edge where
    // CPHA = 0 (measured), and no flag tells of that edge. At the slowest rate
    // half a period is 128 kernel cycles, which a request that ended on EOT
    // alone would show on the pad.

    static void wires_end() {
        auto& bench = Desk::bench;
        quiet();
        HostNss::output(true);
        DcPad::output(true);
        (void)Host::init(Desk::clock);
        bool rests = true;
        for (const SpiMode m : modes) {
            for (const Shape& s : {shapes[1], shapes[2], shapes[6]}) {
                const auto r = request<Host>(s, m, Size::bits8, 2, Rate::div256, SpiEngine::polled);
                const SpiStart a = Host::start(r);
                const bool level = HostSck::read();
                if (a.status != spi_ok || level != spi_cpol(m)) {
                    say(s.name, " in ", mode_name[static_cast<uint8_t>(m)], ": status ", a.status, ", SCK ", level);
                    rests = false;
                }
            }
        }
        bench.verdict("a request that has ended: SCK at its mode's rest, in every mode", rests);

        // AFCNTR: a disabled host holds its clock and its data line; without it
        // the pads go to their pulls.
        bool kept = true;
        bool loose = true;
        for (const SpiMode m : {SpiMode::mode0, SpiMode::mode2}) {
            for (const bool keep : {true, false}) {
                H::reset();
                Config c = calling(Desk::fastest, Size::bits8, m);
                c.keep_outputs = keep;
                (void)H::configure(c);
                // The pull is against the level the block would hold.
                HostSck::function(Desk::host_pins.sck.function, {.pull = spi_cpol(m) ? C::PinPull::down : C::PinPull::up});
                settle();
                const bool level = HostSck::read();
                if (keep) {
                    kept = kept && level == spi_cpol(m);
                } else {
                    loose = loose && level != spi_cpol(m);
                }
            }
        }
        bench.verdict("AFCNTR: a disabled host holds SCK at its mode's rest, against a pull", kept);
        bench.verdict("without it the pad is let go", loose);
        Host::release();
        quiet();
    }

    // =============================================================================
    // w - a window cut in the middle of a frame
    // =============================================================================
    // The select rises inside the third frame of three. The run was not
    // finished, so its end is `closed` whatever stands in its count: the count
    // comes from CTSIZE, of which the manual says that it counts the frames
    // left and not at which edge of a frame (58.11.6). So where it stood is
    // printed, and how many frames each run said it had.

    static void cut_window() {
        auto& bench = Desk::bench;
        using RunEnd = typename Client::RunEnd;
        quiet();
        if (!tempo()) {
            bench.skip_rest("this core is too slow for a host in an interrupt, even at kernel/256");
            return;
        }
        HostNss::output(true);
        C::Interrupts::enable(H::irq());
        const Config c = calling(Rate::div256);
        const uint32_t budget = patience(8, c.bits, c.clock);
        static std::array<uint8_t, 3> out, in;
        for (const Verb v : {Verb::exchange, Verb::receive, Verb::answer}) {
            const char* const name = v == Verb::exchange  ? "exchange()"
                                     : v == Verb::receive ? "receive()"
                                                          : "answer()";
            for (uint8_t i = 0; i < 3u; ++i) {
                out[i] = static_cast<uint8_t>(word(End::client, i, c.bits));
            }
            in.fill(0xEE);
            H::disable();
            (void)H::configure(c);
            wires();
            (void)Client::init(Desk::clock, {.drive_output = v != Verb::receive});
            (void)open_window(c, 3, 2);
            const typename Client::Run r = v == Verb::exchange ? Client::exchange(std::span<const uint8_t>(out),
                                                                                  std::span<uint8_t>(in), budget)
                                           : v == Verb::answer ? Client::answer(std::span<const uint8_t>(out), budget)
                                                               : Client::receive(std::span<uint8_t>(in), budget);
            const uint16_t after = P::remaining();
            const bool over = window_over(3);
            if (!pump_.inside) {
                bench.skip("this core was late: the select rose after the frame and not inside it");
                continue;
            }
            say(name, ": CTSIZE ", static_cast<uint16_t>(pump_.counted), " in the middle of the third frame of three, ", after,
                " once it was cut; the run says ", r.count, " frames, the third ", hex(in[2]));
            bool whole = true;
            for (uint8_t i = 0; v != Verb::answer && i < 2u; ++i) {
                whole = whole && in[i] == word(End::host, i, c.bits);
            }
            bench.verdict(name, " cut in the middle of its third frame: closed, the two whole ones exact",
                          over && r.end == RunEnd::closed && whole);
            bench.verdict(name, " in the next window: complete and exact",
                          run<uint8_t>(v, SpiMode::mode0, Size::bits8, 3, 3, RunEnd::complete, 3));
        }
        Client::release();
        quiet();
    }

    // =============================================================================
    // x - the engines in trouble
    // =============================================================================
    // What the engines meet that is not the block's doing: an address the
    // controller cannot reach, a receive channel held while the frames come, and
    // other transfers on the same controllers. What must hold is one end told,
    // the right status, both lines let go, and the next requests exact.

    static bool ends_with(const typename DmaHost::Request& r, uint8_t due) {
        const bool once = wait([] { return ends_ != 0u; }, patience(r.len, r.bits, r.clock));
        settle();   // a second end would have come by now
        const bool ok = once && ends_ == 1u && DmaHost::status() == due && lines_high();
        if (!ok) {
            say("ends told ", static_cast<uint32_t>(ends_), ", status ", DmaHost::status(), " for ", due, ", select ",
                HostNss::read(), ", D/C ", DcPad::read());
        }
        return ok;
    }

    static void trouble() {
        auto& bench = Desk::bench;
        if constexpr (!engines) {
            bench.skip_rest("this desk names no DMA engines");
        } else {
            quiet();
            const auto clock = tempo();
            if (!clock) {
                bench.skip_rest("this core is too slow for a client in an interrupt, even at kernel/256");
                return;
            }
            const auto host_up = [] {
                HostNss::output(true);
                DcPad::output(true);
                return DmaHost::init(Desk::clock);
            };
            const auto next = [&] {
                return transact<DmaHost>(shapes[0], SpiMode::mode0, Size::bits8, 9, *clock, SpiEngine::dma) &&
                       transact<DmaHost>(shapes[4], SpiMode::mode3, Size::bits16, 5, *clock, SpiEngine::polled);
            };
            (void)host_up();

            if constexpr (requires { Desk::nowhere(true); }) {
                for (const bool source : {true, false}) {
                    auto r = request<DmaHost>(shapes[0], SpiMode::mode0, Size::bits8, 40, *clock, SpiEngine::dma);
                    if (source) {
                        r.tx = lend<Lease::reply>(Desk::nowhere(true));
                    } else {
                        r.rx = lend<Lease::reply>(const_cast<uint8_t*>(Desk::nowhere(false)));
                    }
                    ends_ = 0;
                    const bool away = !DmaHost::start(r).ended;
                    bench.verdict(source ? "a source out of the controller's reach"
                                         : "a destination out of the controller's reach",
                                  ": spi_dma_fault told once, both lines high", away && ends_with(r, spi_dma_fault));
                    bench.verdict("the next ones are exact, on the engines and in the loop", next());
                }
            } else {
                bench.skip("this desk names no address its engines cannot reach");
            }

            if constexpr (requires { Desk::starve(true); }) {
                // Held for half of the run: more frames than the FIFO and the
                // few that cross before the hold, and the channel is back while
                // the clock still runs.
                constexpr uint16_t held = longest / 2u;
                static_assert(held > most + 8u);
                const auto r = request<DmaHost>(shapes[0], SpiMode::mode0, Size::bits8, longest, *clock, SpiEngine::dma);
                ends_ = 0;
                const bool away = !DmaHost::start(r).ended;
                Desk::starve(true);
                pause(held * frame_cycles(Size::bits8, *clock));
                const bool lost = (H::status() & Sr::ovr) != 0u;
                Desk::starve(false);
                bench.verdict("a receive channel held until frames are lost: spi_overrun told once, both lines high",
                              away && lost && ends_with(r, spi_overrun));
                bench.verdict("and the next ones are exact, on the engines and in the loop", next());
            } else {
                bench.skip("this desk holds no channel");
            }
            DmaHost::release();

            if constexpr (requires { Desk::others(true); }) {
                beside_others(host_up);
            } else {
                bench.skip("this desk has no other copies to run");
            }
            Client::release();
            quiet();
        }
    }
    /// The engines beside copies that never pause. The bytes and the statuses
    /// are judged; how long they took is printed.
    static void beside_others(auto host_up) {
        auto& bench = Desk::bench;
        constexpr uint8_t rounds = 10;
        const auto blocks_in = [](bool& ok) {
            const uint32_t t0 = Desk::cycles();
            for (uint8_t i = 0; i < rounds; ++i) {
                ok = on_engines<uint8_t>(calling(), 61) && ok;
            }
            return (Desk::cycles() - t0) / rounds;
        };
        quiet();
        bool ok = true;
        const uint32_t alone = blocks_in(ok);
        Desk::others(true);
        const uint32_t beside = blocks_in(ok);
        bench.verdict("beside other copies: ten blocks of 61 bytes, both ends on the engines at the fastest rate, exact", ok);
        say("a block of 61 lasts ", alone, " cycles alone and ", beside, " beside them, the core's part included");
        // The waits feed the copies too, and a turn of them costs more.
        const auto clock = tempo();
        if (clock) {
            ok = host_up();
            for (uint8_t i = 0; i < rounds; ++i) {
                ok = transact<DmaHost>(shapes[0], SpiMode::mode0, Size::bits8, 100, *clock, SpiEngine::dma) && ok;
            }
            bench.verdict("beside other copies: ten requests of 100 frames on the engines, spi_ok and exact", ok);
        } else {
            bench.skip("beside those copies this core is too slow for a client in an interrupt");
        }
        Desk::others(false);
        bench.verdict("and the copies are exact themselves", Desk::others_right());
        DmaHost::release();
    }

    // ---- the state the vectors share with the letters ----------------------------------

    static inline Pump pump_{};
    static inline Ear ear_{};
    static inline Dozer dozer_{};
    static inline volatile bool waiting_ = false;   ///< the engines are DmaWaiting's
    static inline volatile uint32_t ends_ = 0;
    static inline volatile bool by_hand_ = false;
    static inline volatile uint8_t host_flags_ = 0;
    static inline volatile uint8_t client_flags_ = 0;
};

} // namespace brio
