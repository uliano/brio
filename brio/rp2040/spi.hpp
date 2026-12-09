/*
 * spi.hpp
 *
 * The RP2040's SPI for a program: a host that talks to the devices on a
 * bus (a display, a converter, a flash) through the bus arbiter, or this
 * chip answering as a client. `SpiHost<n, pins, ...>` is the host engine
 * util/spi_bus.hpp's `SpiBus` drives - the arbiter, an active object (a
 * component of a brio program with its own event queue, served one
 * event at a time by the kernel) that takes one request at a time from
 * the program's active objects and replies to each when its transaction
 * ends (docs/design/spi-bus.md); `SpiClient<n, pins>` is the other end
 * of a wire; `Pl022<n>` the resource, one function per register fact.
 * The smallest use, a device on SPI0 through the arbiter, is written out
 * at `SpiHost` below as docs/rp2040/spi.md spells it: the pin set, the
 * host on two DMA channels and the arbiter types, `Dma::init()` and then
 * `Bus::init(clock, 8'000'000)` after the clock task, a GPIO select
 * driven high, a Request posted to the arbiter, and the program's
 * `isr_dma_0` posting `TransferDone` when `Bus::dma_isr()` says the
 * transaction ended.
 *
 * Who calls what. init(), rebase() and release() are setup verbs, main
 * context, after the clock task's init(); init() answers false when the
 * ceiling cannot be produced at this clk_peri or the block did not come
 * up. start() is the arbiter's, called from its dispatch, and returns
 * true when the request completed inside it: a request naming
 * SpiEngine::polled, which spins there for its whole wire time, the empty
 * request (no command, no data), and a request naming SpiEngine::dma that is
 * refused (spi_rejected, nothing on the wire): on a host with no engines, or
 * one the engines cannot carry. Any other request naming dma returns false,
 * rides the engines at whatever length and a TransferDone follows on the DMA
 * line: dma_isr() is that line's body, true when the transaction just
 * completed and the wire with it. A host with engines has a second body,
 * error_isr(), which the program binds in the instance's own vector (isr_spi0
 * / isr_spi1): init() enables that line, every source masked, and arms its
 * receive overrun for each block, so that a frame lost on a full receive FIFO
 * ends the block (docs/pl022/README.md). Left unbound, the instance's vector is
 * the crt's weak alias of Default_Handler, and the first lost frame parks the
 * core in that spin; init() states both lines in the image, and the family's
 * recipe refuses every image it links that leaves one at that default, right
 * after the link (cli/vector_needs.py). The Request's
 * buffers (`cmd`, `tx`,
 * `rx`) are lent (`brio::lend<brio::Lease::reply>`) from the post until
 * the arbiter's reply reaches the requester: untouched and in scope until
 * then, which nothing checks. The client's verbs are its owner's - a
 * loop, or its own vector's body.
 *
 * The SPI chapter's driver (datasheet 4.4: two ARM PL022s) is not here:
 * the PL022 is a licensed design this chip shares with others, so the
 * resource, the host engine and the client are written once in the IP
 * stratum (brio/pl022/spi.hpp, docs/pl022/README.md) and this file is
 * what that file asks of a family -
 *
 *  - the pin table of 2.19.2 (table 279) with its function code;
 *  - `Rp2040Pl022`, the chip traits: the register block and where each
 *    instance's sits, the reset bits of 2.14, the NVIC lines of 2.3.2,
 *    the atomic set/clear aliases of 2.1.2, the DREQ numbers of table
 *    119, the pad type with the function code that routes an SPI to it
 *    and the setup each signal wants, the run-time pin a Request carries
 *    as its select, the microsecond busy-wait `cs_setup_us` is spent on,
 *    and which rate is SSPCLK - clk_peri (2.15.3.1), which
 *    rp2040/clock.hpp feeds from clk_sys undivided by default or from
 *    the crystal under `PeriSource::crystal`, so the bit rate comes from
 *    Clock::pclk_hz and never from a second statement of the rate;
 *  - the public names: `Pl022<n>` the resource, `SpiHost<n, pins, ...>`
 *    the engine `SpiBus` drives and `SpiClient<n, pins>` the other end,
 *    this chip's aliases of the three IP templates.
 *
 * What this silicon puts around the block. Two FIFOs of eight frames
 * each, so a host keeps up to eight frames in flight. The bit rate is
 * clk_peri / (CPSDVSR x (1 + SCR)): 62.5 Mbit/s at the top of a 125 MHz
 * clk_peri for a host, and a client - which needs clk_peri at least
 * twelve times its clock (4.4.3.4) - 10.4 Mbit/s here.
 *
 * SOD does not release the pad on this chip (measured by
 * test_rp2040_spi's letter m - a letter is one command key of the
 * suite's console and the group of verdicts it runs - the pad's own
 * output enable read in GPIO_STATUS under a foreign host's burst): a
 * client's transmit pad is driven whether its select is high or low,
 * and under SOD too - the far host then reading the client's first
 * answer in every frame. The datasheet says why in passing, in
 * 4.4.3.14's list of idle levels - the block's pad-enable output nSSPOE
 * is not connected to the pad here (the RP2350's is). That is why
 * `SpiClient::drive_output(false)` takes the pad away - to no function
 * and no pull, the dark config below - and SOD stays a bit of the
 * resource; the IP file makes the pad the lever for exactly this reason.
 *
 * A host's `cs`, when its pin set names one, is the block's own frame
 * signal SSPFSSOUT (pulsed between frames in modes 0 and 2, held through a
 * run in modes 1 and 3, 4.4.3.10 to 4.4.3.13); a Request's select is a
 * GPIO.
 *
 * The pins are fixed per instance under function 1 (2.19.2, table 279):
 * SPI0 receives on GPIO 0, 4, 16, 20, selects on 1, 5, 17, 21, clocks on
 * 2, 6, 18, 22 and transmits on 3, 7, 19, 23; SPI1 on 8, 12, 24, 28 /
 * 9, 13, 25, 29 / 10, 14, 26 / 11, 15, 27. `spi_pins_valid` is that
 * table. A host's transaction select is not among them: it is a GPIO the
 * Request carries (the IP file says why), while the client's select is
 * the pad.
 *
 * The line. The four maskable sources of an instance combine into one
 * NVIC line (SPI0_IRQ, SPI1_IRQ, 2.3.2); a client's program binds
 * isr_spi0 / isr_spi1 to its isr() body, and a host's with engines to the
 * host's error_isr(), beside dma_isr() in its DMA line (above). A host with no engines
 * leaves the line alone.
 *
 * The DMA engines ride any two channels, told the instance's requests
 * (Dreq::spi{n}_tx / spi{n}_rx, table 119) at arm(), which init() calls:
 * `Dma::init()` comes first. The IP file raises the requests around the
 * engines and nowhere else, which is what this chip's controller wants:
 * a request standing with no channel behind it banks credits the next
 * block would spend on a FIFO that has not got the data
 * (rp2040/dma.hpp).
 */

#pragma once

#include <stdint.h>

#include "rp2040/device.hpp"

// This chip's busy-wait comes first: the traits below hand the IP file
// `DelayRate`, a type of this family, and the driver spends `cs_setup_us`
// by calling that type's own verb - so the verb is in scope where the
// driver that calls it is defined.
#include "rp2040/delay.hpp"

#include "pl022/spi.hpp"
#include "rp2040/dma_engine.hpp"
#include "rp2040/nvic.hpp"
#include "rp2040/pin.hpp"
#include "rp2040/platform.hpp"
#include "rp2040/resets.hpp"

namespace brio {

// ---- the pads --------------------------------------------------------------------

/// Which pins carry the four signals: each the instance's own under
/// function 1, or none (0xFF). The client's `cs` is the peripheral's
/// select input; a host's, when named, its frame signal SSPFSSOUT - the
/// select a multi-frame transaction needs is a GPIO the Request carries.
struct SpiPins {
    uint8_t sck = 0xFFu;
    uint8_t tx = 0xFFu;
    uint8_t rx = 0xFFu;
    uint8_t cs = 0xFFu;
};

constexpr bool spi_sck_pin(uint8_t n, uint8_t p) { return p < gpio_count && (p & 3u) == 2u && ((p >> 3) & 1u) == n; }
constexpr bool spi_tx_pin(uint8_t n, uint8_t p) { return p < gpio_count && (p & 3u) == 3u && ((p >> 3) & 1u) == n; }
constexpr bool spi_rx_pin(uint8_t n, uint8_t p) { return p < gpio_count && (p & 3u) == 0u && ((p >> 3) & 1u) == n; }
constexpr bool spi_cs_pin(uint8_t n, uint8_t p) { return p < gpio_count && (p & 3u) == 1u && ((p >> 3) & 1u) == n; }

/// A link needs SCK; every pin named must be the instance's own for
/// its signal; no two the same.
constexpr bool spi_pins_valid(uint8_t n, const SpiPins& p) {
    if (n > 1u || !spi_sck_pin(n, p.sck)) {
        return false;
    }
    if (p.tx != 0xFFu && !spi_tx_pin(n, p.tx)) { return false; }
    if (p.rx != 0xFFu && !spi_rx_pin(n, p.rx)) { return false; }
    if (p.cs != 0xFFu && !spi_cs_pin(n, p.cs)) { return false; }
    return true;
}

// ---- what this chip tells the PL022 driver ----------------------------------------

/**
 * The chip traits brio/pl022/spi.hpp is instantiated with: every fact
 * about the PL022 that is the RP2040's rather than ARM's, and nothing
 * else. Nothing above this file ever names it.
 */
struct Rp2040Pl022 {
    Rp2040Pl022() = delete;

    using Regs = SPI0_Type;
    using Irq = IRQn_Type;
    using Interrupts = Nvic;
    using Pins = SpiPins;
    using PinRef = brio::PinRef;
    using DmaRequest = Dreq;
    using DelayRate = brio::DelayRate;

    /// SPI0 and SPI1, both with 8-deep FIFOs (4.4.2).
    static constexpr uint8_t instances = 2;
    static constexpr uint8_t fifo_depth = 8;
    /// What a pin set puts in a signal it does not route.
    static constexpr uint8_t no_pad = 0xFFu;
    /// Whether a host may be given util/placement.hpp's InRam: the
    /// family's platform answers (its linker script collects
    /// `.fast_text`).
    static constexpr bool places_fast_text = Rp2040Platform<>::places_fast_text;

    template <uint8_t i>
    static Regs& regs() { return *(i == 0 ? SPI0 : SPI1); }
    template <uint8_t i>
    static constexpr Irq irq() { return i == 0 ? SPI0_IRQ_IRQn : SPI1_IRQ_IRQn; }

    /// The instance's bit in the subsystem reset controller (2.14).
    template <uint8_t i>
    static constexpr uint32_t reset_bit() { return i == 0 ? ResetBlock::spi0 : ResetBlock::spi1; }

    template <uint8_t i>
    static bool reset() { return Resets::cycle(reset_bit<i>()); }
    template <uint8_t i>
    static bool released() { return Resets::released(reset_bit<i>()); }
    template <uint8_t i>
    static void hold() { Resets::hold(reset_bit<i>()); }

    /// Table 119: the two data requests of an instance.
    template <uint8_t i>
    static constexpr DmaRequest tx_request() { return i == 0 ? Dreq::spi0_tx : Dreq::spi1_tx; }
    template <uint8_t i>
    static constexpr DmaRequest rx_request() { return i == 0 ? Dreq::spi0_rx : Dreq::spi1_rx; }

    /// The atomic register aliases of 2.1.2: one bus write, no
    /// read-modify-write.
    static void set_bits(volatile uint32_t& reg, uint32_t bits) { hw_set(reg, bits); }
    static void clear_bits(volatile uint32_t& reg, uint32_t bits) { hw_clear(reg, bits); }

    /// The pin table above, and the four signals of a pin set.
    static constexpr bool pins_valid(uint8_t n, const Pins& p) { return spi_pins_valid(n, p); }
    static constexpr uint8_t sck_pad(const Pins& p) { return p.sck; }
    static constexpr uint8_t tx_pad(const Pins& p) { return p.tx; }
    static constexpr uint8_t rx_pad(const Pins& p) { return p.rx; }
    static constexpr uint8_t cs_pad(const Pins& p) { return p.cs; }

    /// The pad as a type, the function code that routes an SPI to it
    /// (2.19.2: F1 on every SPI pin), and the electrical setup each
    /// signal wants. The two pulled ones are the host's receive - this
    /// chip's pads come up pulled down, so an answer line with nothing
    /// driving it would read as zeros rather than as the idle ones a bus
    /// expects - and the client's select, so an unwired select reads
    /// not-selected. The client's receive is driven by the host whenever
    /// it matters and takes no pull.
    template <uint8_t pin>
    using Pad = Pin<pin>;
    static constexpr PinFunction pad_function = PinFunction::spi;
    static constexpr PinConfig sck_pad_config() { return {}; }
    static constexpr PinConfig tx_pad_config() { return {}; }
    static constexpr PinConfig host_rx_pad_config() { return {.pull = PinPull::up}; }
    static constexpr PinConfig client_rx_pad_config() { return {}; }
    static constexpr PinConfig cs_pad_config() { return {.pull = PinPull::up}; }
    /// The dark listener's answer line: FUNCSEL's null function (nothing
    /// drives the pad) and no pull - the far host's receive pad carries
    /// the pull-up that holds the wire, and the pad's reset pull-down
    /// would fight it.
    static constexpr PinFunction no_function = PinFunction::none;
    static constexpr PinConfig dark_pad_config() { return {}; }

    /// Two engines of one host must not share a channel: on this chip a
    /// request is a field any channel takes, so the channel is the
    /// identity (rp2040/dma_engine.hpp).
    template <typename Tx, typename Rx>
    static constexpr bool engines_distinct() { return uart_engines_distinct<Tx, Rx>(); }

    /// The microsecond busy-wait of this core (rp2040/delay.hpp, over
    /// cortexm/delay.hpp): the factor for a rate, computed once per
    /// clock change so no division runs while a chip select settles.
    static constexpr DelayRate delay_rate(uint32_t hz) { return brio::delay_rate(hz); }

    /// SSPCLK is clk_peri (2.15.3.1) - `Clock::pclk_hz`, the one truth
    /// about the rate the bit rate is divided from.
    template <typename Clock>
    static constexpr uint32_t sspclk_hz(Clock) { return Clock::pclk_hz; }
};

static_assert(Pl022Chip<Rp2040Pl022>);

// ---- the public names --------------------------------------------------------------

/// The resource: which instance, where its registers are, its reset bit,
/// its NVIC line, and the whole of the PL022's programmer's model.
template <uint8_t n>
using Pl022 = Pl022Ssp<Rp2040Pl022, n>;

/**
 * The engine `SpiBus` (= `BusMaster`) drives, over Pl022<n>.
 *
 *   constexpr brio::SpiPins pins{.sck = 18, .tx = 19, .rx = 16};
 *   using Bus = brio::SpiHost<0, pins, brio::DmaTxEngine<4, uint16_t>,
 *                             brio::DmaRxEngine<5, uint16_t>>;
 *   using Spi = brio::SpiBus<Bus, P, 4>;              // the arbiter AO
 *   using Cs = brio::Pin<17>;
 *
 *   brio::Dma::init();                                // before the host binds its engines
 *   Bus::init(clock, 8'000'000);                      // a ceiling for the bus
 *   Cs::output(true);
 *
 *   Bus::Request r{};
 *   r.cs = Cs::ref();
 *   r.cmd = brio::lend<brio::Lease::reply>(cmd);  r.cmd_len = 1;
 *   r.tx = brio::lend<brio::Lease::reply>(pixels); r.len = 64;
 *   r.clock = brio::SpiClocks::div4;                  // clamped to the ceiling
 *   r.mode = brio::SpiMode::mode0;
 *   r.reply = brio::reply_to<Display, brio::SpiDone>();
 *   r.engine = brio::SpiEngine::dma;
 *   brio::post<Spi>(r);                               // asynchronous
 *
 *   extern "C" void isr_dma_0() {
 *       if (Bus::dma_isr()) { brio::post<Spi>(brio::TransferDone{Bus::status()}); }
 *   }
 *   extern "C" void isr_spi0() {                      // SPI0's own line: a frame lost ends the block here
 *       if (Bus::error_isr()) { brio::post<Spi>(brio::TransferDone{Bus::status()}); }
 *   }
 *
 * Line by line: the pin set names SPI0's own pads under function 1
 * (spi_pins_valid refuses another instance's at compile time); `Bus` is
 * the engine with rp2040/dma.hpp's two engines on channels 4 and 5,
 * reporting on DMA_IRQ_0 (the placement at its default, InFlash); `Spi`
 * is the arbiter with a queue of four requests; `Cs` is the GPIO the
 * Request selects through, driven high before the first request;
 * `Dma::init()` comes before init(), which binds the engines; init()
 * takes the clock task's tag and a ceiling for the whole bus - here 8
 * MHz, so the request's `div4`, 31.25 MHz at a 125 MHz clk_peri, runs at
 * the ceiling's setting, 7.8125 MHz, and enables the line the engines
 * report on (their arm() does). `cmd` goes out first, then `pixels`, with
 * a D/C line low for the command and high for the data only when the
 * request names one in `r.dc` (none here); the request names the engines, so
 * the 64 data frames ride them, the one command frame going out in the loop
 * inside start() first, the command rule whatever its length. `cmd`
 * and `pixels` are lent until `Display` receives its SpiDone. The two
 * handlers are the DMA line's vector and SPI0's under the pico-sdk's names,
 * the second, with error_isr(), because init() enables SPI0's line for the
 * receive overrun (an image that leaves it to the crt's default spin is
 * refused right after its link), and their
 * post is legal from an interrupt handler (kernel/post.hpp).
 *
 * The two engine slots take rp2040/dma.hpp's DmaTxEngine / DmaRxEngine
 * on any two channels, both or neither, both of one element: uint16_t
 * (SSPDR's width) carries 8- and 16-bit frames alike, and a 16-bit request off
 * a half-word, or on byte engines, is refused. A host with no engines (both
 * slots left at NoDmaEngine) runs polled requests alone and refuses one naming
 * dma (`has_dma`). `Placement`, the last
 * parameter, is util/placement.hpp's tag: InRam makes start() and the DMA
 * line's body one flattened instance each in SRAM
 * (docs/rp2040/platform.md, "A handler in SRAM").
 */
template <uint8_t n, SpiPins pins, typename TxEngine = NoDmaEngine, typename RxEngine = NoDmaEngine,
          typename Placement = InFlash>
using SpiHost = Pl022Host<Rp2040Pl022, n, pins, TxEngine, RxEngine, Placement>;

/**
 * The other end of the wire, over Pl022<n>: the select goes to the
 * peripheral here (the PL022 in slave mode frames on SSPFSSIN).
 *
 *   constexpr brio::SpiPins client_pins{.sck = 10, .tx = 11, .rx = 8, .cs = 9};
 *   using Client = brio::SpiClient<1, client_pins>;
 *   Client::init(clock, {.mode = brio::SpiMode::mode1});
 *
 * A client needs clk_peri at least twelve times the far host's SCK, and
 * a host holding one GPIO select for a whole transaction reaches it for
 * more than one frame only in modes 1 and 3 (SPH = 0 freezes the shift
 * register under a held select, 4.4.3.10 and 4.4.3.12). Its answers go
 * into the transmit FIFO before the host's clock (`enable(first)`, then
 * `write()`), from a loop or from its own vector's body - one owner.
 */
template <uint8_t n, SpiPins pins>
using SpiClient = Pl022Client<Rp2040Pl022, n, pins>;

} // namespace brio
