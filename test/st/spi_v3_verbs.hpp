// The half of the SPI's family smoke units that is the same on every
// family: the driver of version 3 of ST's SPI / I2S block
// (brio/st/spi_v3.hpp) with every verb instantiated, and the checks of
// its pure arithmetic. Each family's test/family_<name>/spi.cpp includes
// its own SPI header, checks its own table, and instantiates the templates
// below on its own types - its instances, a host and a client on its pads,
// its clock - so that the family's sweep compiles every verb on every
// device header. None of this runs: a unit compiles or it does not.
//
// The parts a family may lack are templates of their own, and a family
// without them does not instantiate them: spi_v3_engine_host_verbs() and
// spi_v3_wide_host_verbs() want DMA engines, spi_v3_placed_host_verbs() and
// spi_v3_placed_engine_host_verbs() a platform that places code in SRAM.
#pragma once

#include <stdint.h>

#include <span>
#include <type_traits>

#include "st/spi_v3.hpp"

namespace spi_v3_test {

using namespace brio;

using Cr1 = SpiV3Regs::Cr1;
using Cr2 = SpiV3Regs::Cr2;
using I2scfgr = SpiV3Regs::I2scfgr;
using I2spr = SpiV3Regs::I2spr;

// ---- the baud arithmetic, all eight codes -----------------------------------

static_assert(spi_division(SpiClock::div2) == 2 && spi_division(SpiClock::div256) == 256);
static_assert(spi_sck_hz(64'000'000, SpiClock::div2) == 32'000'000);
static_assert(spi_sck_hz(64'000'000, SpiClock::div4) == 16'000'000);
static_assert(spi_sck_hz(64'000'000, SpiClock::div8) == 8'000'000);
static_assert(spi_sck_hz(64'000'000, SpiClock::div16) == 4'000'000);
static_assert(spi_sck_hz(64'000'000, SpiClock::div32) == 2'000'000);
static_assert(spi_sck_hz(64'000'000, SpiClock::div64) == 1'000'000);
static_assert(spi_sck_hz(64'000'000, SpiClock::div128) == 500'000);
static_assert(spi_sck_hz(64'000'000, SpiClock::div256) == 250'000);
static_assert(spi_max_sck_hz(64'000'000) == 32'000'000);
static_assert(spi_min_sck_hz(64'000'000) == 250'000);
static_assert(spi_rate_for(64'000'000, 10'000'000) == SpiClock::div8);
static_assert(spi_rate_for(16'000'000, 1'000'000) == SpiClock::div16);
static_assert(!spi_rate_for(64'000'000, 100'000).has_value());

// ---- the frame sizes --------------------------------------------------------

static_assert(spi_data_size_valid(SpiDataSize::bits4));
static_assert(spi_data_size_valid(SpiDataSize::bits16));
static_assert(!spi_data_size_valid(static_cast<SpiDataSize>(2)));
static_assert(spi_data_bits(SpiDataSize::bits12) == 12);
static_assert(spi_frame_mask(SpiDataSize::bits12) == 0x0FFFu);
static_assert(spi_frame_is_halfword(SpiDataSize::bits16));
static_assert(!spi_frame_is_halfword(SpiDataSize::bits4));

// ---- the register words -----------------------------------------------------

static_assert((spi_cr1(SpiConfig{}) & Cr1::mstr) != 0u);
static_assert((spi_cr1(SpiConfig{}) & Cr1::ssi) != 0u);   // a master selects nothing
static_assert((spi_cr1(SpiConfig{.role = SpiRole::client}) & Cr1::ssi) == 0u);
static_assert((spi_cr1(SpiConfig{.mode = SpiMode::mode3}) & (Cr1::cpol | Cr1::cpha)) == (Cr1::cpol | Cr1::cpha));
static_assert(Cr2::ds.in(spi_cr2(SpiConfig{})) == 7u);
static_assert((spi_cr2(SpiConfig{}) & Cr2::frxth) != 0u);   // 8-bit: quarter
static_assert((spi_cr2(SpiConfig{.bits = SpiDataSize::bits16}) & Cr2::frxth) == 0u);
static_assert((spi_cr2(SpiConfig{.nss = SpiNss::hardware_pulse}) & (Cr2::nssp | Cr2::ssoe)) ==
              (Cr2::nssp | Cr2::ssoe));
static_assert((spi_cr1(SpiConfig{.nss = SpiNss::hardware_input}) & Cr1::ssm) == 0u);

// ---- the I2S arithmetic, against 35.7.4's own formulas ----------------------

static_assert(i2s_data_bits(I2sDataLength::bits24) == 24);
static_assert(i2s_channel_bits(I2sDataLength::bits16, I2sChannelLength::bits16) == 16);
static_assert(i2s_channel_bits(I2sDataLength::bits32, I2sChannelLength::bits16) == 32);
static_assert((i2s_cfgr(I2sConfig{}) & I2scfgr::i2smod) != 0u);
static_assert(I2scfgr::i2scfg.in(i2s_cfgr(I2sConfig{.mode = I2sMode::slave_receive})) == 1u);
static_assert((i2s_pr(I2sConfig{.divider = 21, .master_clock_out = true}) & I2spr::mckoe) != 0u);
static_assert(I2spr::i2sdiv.in(i2s_pr(I2sConfig{.divider = 21})) == 21u);
// Fs = f / (32 x (CHLEN + 1) x (2 x DIV + ODD)) without MCK.
static_assert(i2s_sampling_hz(64'000'000, I2sConfig{.divider = 21}) == 47'619);
// ...and f / (256 x (2 x DIV + ODD)) with it.
static_assert(i2s_sampling_hz(64'000'000, I2sConfig{.divider = 3, .master_clock_out = true}) == 41'666);
// PCM halves both denominators.
static_assert(i2s_sampling_hz(64'000'000, I2sConfig{.standard = I2sStandard::pcm, .divider = 21}) == 95'238);
static_assert(!i2s_config_valid(I2sConfig{.divider = 0}));
static_assert(i2s_config_valid(I2sConfig{.mode = I2sMode::slave_receive, .divider = 0}));

// ---- the pads' arithmetic, on a family's own SpiPins ------------------------

/// `Sel` is the family's PinSel; ports A and B are everywhere.
template <typename Sel>
consteval bool spi_v3_pins_rules() {
    using Pins = StSpiPins<Sel>;
    return !spi_pins_valid(Pins{}) &&   // no SCK
           !spi_pins_valid(Pins{.sck = {'B', 3}, .miso = {'B', 3}, .mosi = {}, .nss = {}}) &&
           spi_pins_valid(Pins{.sck = {'B', 3}, .miso = {}, .mosi = {'B', 5}, .nss = {}}) &&
           !Pins{.sck = {'B', 3}, .miso = {}, .mosi = {'B', 5}, .nss = {}}.has_nss();
}

// ---- the resource -------------------------------------------------------------

/// Every verb of one instance. `i2s_code` is one of the family's I2sClock
/// codes. On an instance with no I2S the I2S verbs compile too, and refuse.
template <typename S>
void spi_v3_resource_verbs(typename S::I2sClock i2s_code) {
    static_assert(S::has_crc && S::has_ti_mode && S::has_nss_pulse);
    static_assert(S::fifo_bits == 32);

    S::bus_clock(true);
    (void)S::bus_clock();
    S::reset();
    (void)S::regs();
    (void)S::irq();
    (void)S::dma_rx_request();
    (void)S::dma_tx_request();
    (void)S::data_address();
    (void)S::i2s_kernel_clock(i2s_code);
    (void)S::i2s_kernel_clock();

    (void)S::configure(SpiConfig{});
    (void)S::enabled();
    S::enable();
    (void)S::disable();
    (void)S::disable_receive_only();
    S::flush_rx();

    (void)S::role(SpiRole::client);
    (void)S::role();
    (void)S::mode(SpiMode::mode2);
    (void)S::mode();
    (void)S::clock(SpiClock::div64);
    (void)S::clock();
    (void)S::bit_order(true);
    (void)S::lsb_first();
    (void)S::data_size(SpiDataSize::bits16);
    (void)S::data_size();
    S::rx_threshold(SpiRxThreshold::half);
    (void)S::rx_threshold();
    (void)S::direction(SpiDirection::bidi_transmit);
    (void)S::direction();
    S::bidi_output(false);
    (void)S::nss(SpiNss::hardware_input);
    (void)S::nss();
    S::software_select(true);
    (void)S::software_selected();
    (void)S::frame_format(SpiFrameFormat::ti);
    (void)S::frame_format();

    (void)S::crc(true, SpiCrcLength::crc16);
    (void)S::crc();
    (void)S::crc_length();
    (void)S::crc_polynomial(0x1021u);
    (void)S::crc_polynomial();
    S::crc_next();
    (void)S::crc_next_pending();
    (void)S::rx_crc();
    (void)S::tx_crc();
    (void)S::restart_crc();

    (void)S::dma_transmit(true);
    (void)S::dma_receive(true);
    (void)S::dma_transmit();
    (void)S::dma_receive();
    (void)S::last_dma_transmit_odd(true);
    (void)S::last_dma_receive_odd(true);

    S::data_byte(0x5A);
    (void)S::data_byte();
    S::data_halfword(0x1234);
    (void)S::data_halfword();
    S::data(SpiDataSize::bits16, 0x0FFF);
    (void)S::data(SpiDataSize::bits8);

    (void)S::status();
    (void)S::rxne();
    (void)S::txe();
    (void)S::busy();
    (void)S::channel_right();
    (void)S::tx_level();
    (void)S::rx_level();
    (void)S::overrun();
    (void)S::mode_fault();
    (void)S::crc_error();
    (void)S::frame_error();
    (void)S::underrun();
    S::clear_overrun();
    S::clear_mode_fault();
    S::clear_crc_error();
    S::clear_frame_error();
    S::clear_underrun();

    S::interrupts(SpiInterrupt::all, false);
    (void)S::interrupts();
    S::rxne_interrupt(true);
    S::txe_interrupt(true);
    S::error_interrupt(true);
    (void)S::isr();

    (void)S::i2s_mode();
    (void)S::i2s_enabled();
    (void)S::i2s_configure(I2sConfig{});
    (void)S::spi_mode();
    (void)S::i2s_enable();
    (void)S::i2s_stop_transmit();
    S::i2s_disable();
    (void)S::i2s_configuration();
    (void)S::i2s_standard();
    (void)S::i2s_data_length();
    (void)S::i2s_channel_length();
    (void)S::i2s_divider();
    (void)S::i2s_divider_odd();
    (void)S::i2s_master_clock_out();
}

/// The verbs through which an instance meets its table - the bus clock's
/// register, the reset, the interrupt body, the I2S half - for the
/// instances beside the one spi_v3_resource_verbs() goes through.
template <typename S>
void spi_v3_instance_verbs(SpiRole role, I2sMode i2s_mode) {
    S::bus_clock(true);
    S::reset();
    (void)S::configure(SpiConfig{.role = role});
    (void)S::isr();
    (void)S::i2s_configure(I2sConfig{.mode = i2s_mode});   // refused on an instance with no I2S
}

// ---- the host -------------------------------------------------------------------

/// A host with no engines, every verb.
template <typename Host, typename Clock>
void spi_v3_host_verbs() {
    using Config = typename Host::Config;
    using Speed = decltype(Config::sck_speed);
    static_assert(!Host::has_engines && !Host::has_dma);
    static_assert(std::is_trivially_copyable_v<typename Host::Request>);
    static_assert(Config{}.sck_speed == Speed::medium && Config{}.mosi_speed == Speed::medium,
                  "the pads' default class is medium, the class of a bus of wires (docs/st/spi_v3.md, \"The pads\")");

    constexpr Clock clock;
    (void)Host::init(clock, 8'000'000);
    // The pads' classes as configuration: written by init(), once; the
    // two verbs move them between transactions.
    (void)Host::init(clock, Config{.max_sck_hz = 8'000'000, .sck_speed = Speed::medium, .mosi_speed = Speed::high});
    (void)Host::init(clock, {.mosi_speed = Speed::low});
    Host::sck_speed(Speed::high);
    (void)Host::sck_speed();
    Host::mosi_speed(Speed::medium);
    (void)Host::mosi_speed();
    (void)Host::clock_for(1'000'000);
    (void)Host::sck_hz(SpiClock::div8);
    (void)Host::max_sck_hz();
    (void)Host::ceiling_clock();
    (void)Host::reference_hz();
    Host::commit(16'000'000);
    (void)Host::fail_over(16'000'000);
    (void)Host::clock_lost();
    Host::prime(SpiMode::mode3, SpiClock::div4);
    Host::prime(SpiMode::mode0, SpiClock::div4, SpiDataSize::bits12);

    static const uint8_t cmd[2] = {0x9F, 0x00};
    static uint8_t rx[8]{};
    typename Host::Request r{};
    r.cmd = lend<Lease::reply>(cmd);
    r.cmd_len = 2;
    r.rx = lend<Lease::reply>(rx);
    r.len = 8;
    r.clock = SpiClock::div8;
    r.mode = SpiMode::mode0;
    r.bits = SpiDataSize::bits8;
    r.engine = SpiEngine::polled;
    (void)Host::start(r);
    r.engine = SpiEngine::dma;
    (void)Host::start(r);   // refused: spi_rejected, nothing on the wire
    (void)Host::dma_isr();
    (void)Host::status();
    (void)Host::recover();
    Host::release();
}

/// A host brought up and put away: an instance's pads and line.
template <typename Host, typename Clock>
void spi_v3_host_lifecycle() {
    constexpr Clock clock;
    (void)Host::init(clock);
    Host::release();
}

/// A host on two DMA engines a byte wide.
template <typename EngineHost, typename Clock>
void spi_v3_engine_host_verbs() {
    static_assert(EngineHost::has_engines && EngineHost::has_dma);
    constexpr Clock clock;
    static const uint8_t cmd[2] = {0x9F, 0x00};
    (void)EngineHost::init(clock);
    typename EngineHost::Request e{};
    e.engine = SpiEngine::dma;
    e.tx = lend<Lease::reply>(cmd);
    e.len = 2;
    (void)EngineHost::start(e);
    e.cmd = lend<Lease::reply>(cmd);
    e.cmd_len = 2;
    e.len = 0;
    (void)EngineHost::start(e);   // a command alone: the whole request on the engines
    (void)EngineHost::dma_isr();
    (void)EngineHost::recover();
    EngineHost::release();
}

/// A host on two DMA engines a half-word wide: a frame of either width on
/// the DMA, the beat chosen at each start().
template <typename WideHost, typename Clock>
void spi_v3_wide_host_verbs() {
    static_assert(WideHost::has_engines && WideHost::has_dma);
    constexpr Clock clock;
    static const uint8_t out[2] = {0x9F, 0x00};
    (void)WideHost::init(clock);
    typename WideHost::Request w{};
    w.engine = SpiEngine::dma;
    w.tx = lend<Lease::reply>(out);
    w.len = 1;
    w.bits = SpiDataSize::bits16;
    (void)WideHost::start(w);
    w.engine = SpiEngine::polled;
    (void)WideHost::start(w);
    (void)WideHost::dma_isr();
    (void)WideHost::recover();
    WideHost::release();
}

/// A host whose polled transaction is placed in SRAM (util/placement.hpp's
/// InRam), with no engines; `Host` is the same bus in flash.
template <typename RamHost, typename Host, typename Clock>
void spi_v3_placed_host_verbs() {
    static_assert(RamHost::placed_in_ram && !Host::placed_in_ram);
    // The placement moves code, never the Request a device client fills.
    static_assert(sizeof(typename RamHost::Request) == sizeof(typename Host::Request));
    constexpr Clock clock;
    static const uint8_t out[4] = {1, 2, 3, 4};
    static uint8_t in[4] = {};
    (void)RamHost::init(clock);
    typename RamHost::Request r{};
    r.tx = lend<Lease::reply>(out);
    r.rx = lend<Lease::reply>(in);
    r.len = 4;
    r.engine = SpiEngine::polled;
    (void)RamHost::start(r);   // the polled transaction, in SRAM
    r.engine = SpiEngine::dma;
    (void)RamHost::start(r);   // refused: no engines
    RamHost::release();
}

/// The same placement on a host with engines.
template <typename RamEngineHost, typename EngineHost, typename Clock>
void spi_v3_placed_engine_host_verbs() {
    static_assert(RamEngineHost::placed_in_ram && !EngineHost::placed_in_ram);
    constexpr Clock clock;
    static const uint8_t out[4] = {1, 2, 3, 4};
    (void)RamEngineHost::init(clock);
    typename RamEngineHost::Request e{};
    e.tx = lend<Lease::reply>(out);
    e.len = 4;
    e.engine = SpiEngine::polled;
    (void)RamEngineHost::start(e);
    e.engine = SpiEngine::dma;
    (void)RamEngineHost::start(e);
    (void)RamEngineHost::dma_isr();
    RamEngineHost::release();
}

// ---- the client -----------------------------------------------------------------

/// A client's three runs over one frame type.
template <typename Peer, typename Frame, size_t N>
void spi_v3_client_runs(const Frame (&answers)[N], Frame (&got)[N]) {
    const typename Peer::Run a = Peer::answer(std::span<const Frame>(answers), 100000u);
    (void)a.count;
    (void)(a.end == Peer::RunEnd::closed);
    (void)Peer::exchange(std::span<const Frame>(answers), std::span<Frame>(got), 100000u);
    (void)Peer::receive(std::span<Frame>(got), 100000u);
}

/// A client with a select pad, every verb; `NoSelectPeer` is a client with
/// none (a software select), whose runs end on their count or their budget,
/// the pad's look compiled out.
template <typename Peer, typename NoSelectPeer, typename Clock>
void spi_v3_client_verbs() {
    using Speed = decltype(Peer::Config::miso_speed);
    static_assert(Peer::frames_ahead == 2);
    static_assert(Peer::has_nss_pad && !NoSelectPeer::has_nss_pad);
    static_assert(typename Peer::Config{}.miso_speed == Speed::medium,
                  "the pads' default class is medium, the class of a bus of wires (docs/st/spi_v3.md, \"The pads\")");

    constexpr Clock clock;
    (void)Peer::init(clock, {.mode = SpiMode::mode0, .bits = SpiDataSize::bits8});
    (void)Peer::init(clock, {.mode = SpiMode::mode1, .drive_output = true, .miso_speed = Speed::medium});
    Peer::enable(0xA5, 0x5A);
    Peer::enable();
    // The runs at both frame widths, with and without a pad.
    static const uint8_t answers[5] = {1, 2, 3, 4, 5};
    static uint8_t got[5] = {};
    static const uint16_t answers16[2] = {0x1FF, 0x100};
    static uint16_t got16[2] = {};
    spi_v3_client_runs<Peer>(answers, got);
    spi_v3_client_runs<Peer>(answers16, got16);
    spi_v3_client_runs<NoSelectPeer>(answers, got);
    Peer::write(0x33);
    (void)Peer::writable();
    (void)Peer::poll();
    (void)Peer::selected();
    Peer::select(true);
    Peer::drive_output(false);
    (void)Peer::overrun();
    Peer::clear_overrun();
    (void)Peer::crc_error();
    Peer::clear_crc_error();
    (void)Peer::frame_error();
    Peer::clear_frame_error();
    (void)Peer::status();
    (void)Peer::isr();
    Peer::rxne_interrupt(true);
    Peer::error_interrupt(true);
    (void)Peer::bits();
    (void)Peer::disable();
    Peer::release();
}

} // namespace spi_v3_test
