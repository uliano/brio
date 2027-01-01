// The half of the I2C's family smoke units that is the same on every
// family: the driver of versions 2 and 3 of ST's I2C block
// (brio/st/i2c_v2.hpp) with every verb instantiated. Each family's
// test/family_<name>/ unit includes its own I2C header, checks its own
// table, and instantiates the templates below on its own types - its
// instances, a host and a client on its pads, its clock - so that the
// family's sweep compiles every verb on every device header. None of this
// runs: a unit compiles or it does not.
//
// i2c_v2_engine_host_verbs() wants DMA engines, and a family without them
// does not instantiate it.
#pragma once

#include <stdint.h>

#include <span>
#include <type_traits>

#include "st/i2c_v2.hpp"
#include "util/i2c_bus.hpp"

namespace i2c_v2_test {

using namespace brio;

// ---- the resource --------------------------------------------------------------

/// `k` is a kernel clock of the family's.
template <typename S>
void i2c_v2_resource_verbs(typename S::KernelClock k) {
    static_assert(S::has_auto_clear == StI2cAutoClears<typename S::Regs>);
    (void)S::regs();
    (void)S::dma_rx_request();
    (void)S::dma_tx_request();
    (void)S::tx_address();
    (void)S::rx_address();
    S::bus_clock(true);
    (void)S::bus_clock();
    S::reset();
    (void)S::kernel_clock(k);
    (void)S::kernel_clock();
    (void)S::enabled();
    S::enable();
    (void)S::disable();
    (void)S::cycle();
    S::restart();
    (void)S::configure(StI2cConfig{.timing = StI2cTiming{1, 39, 15, 7, 13}, .pec = true});
    (void)S::timing(StI2cTiming{});
    (void)S::timing();
    (void)S::timing_reg();
    (void)S::filters(StI2cFilters{.analog = false, .digital = 4});
    (void)S::filters();
    (void)S::no_stretch(true);
    (void)S::no_stretch();
    (void)S::byte_control(true);
    (void)S::byte_control();
    S::general_call(true);
    (void)S::general_call();
    if constexpr (StI2cOwnFmPlus<typename S::Regs>) {
        (void)S::fast_plus(true);
        (void)S::fast_plus();
    }
    if constexpr (S::has_auto_clear) {
        S::auto_clear(true, false);
        (void)S::addr_auto_clear();
        (void)S::stop_auto_clear();
    }
    (void)S::wake_from_stop(true);
    (void)S::wake_from_stop();
    (void)S::addresses(StI2cAddressConfig{.own = 0x155, .mode = StI2cAddressMode::ten_bit, .second = 0x40,
                                          .second_mask = StI2cOa2Mask::low_2, .second_enable = true});
    (void)S::oar1();
    (void)S::oar2();
    (void)S::own_address();
    (void)S::own_address10();
    (void)S::holds_target();
    (void)S::cr2_word(0x42, false, 1, true, false, StI2cAddressMode::seven_bit, false);
    (void)S::transfer(0x155, true, 4, true, false, StI2cAddressMode::ten_bit, true);
    (void)S::transfer_now(0x42, false, 4, true);
    S::start();
    (void)S::starting();
    S::stop();
    S::end_after_next_byte();
    (void)S::reload(255, true, false);
    (void)S::nbytes();
    (void)S::cr2();
    S::nack_next(true);
    (void)S::pec_byte(true);
    (void)S::pec();
    (void)S::ten_bit_nack_stuck();
    (void)S::data();
    S::data(0x5A);
    S::flush_tx();
    S::raise_txis();
    (void)S::flags();
    (void)S::flag(StI2cFlag::busy);
    S::clear(StI2cClear::all);
    (void)S::busy();
    (void)S::host_reads();
    (void)S::matched_address();
    S::interrupt(StI2cInterrupt::all, true);
    (void)S::interrupts();
    S::enables(StI2cInterrupt::error);
    (void)S::pending_events();
    (void)S::pending_errors();
    (void)S::pending();
    S::dma_transmit(true);
    S::dma_receive(true);
    (void)S::dma_transmit();
    (void)S::dma_receive();
    (void)S::timeouts(0xC3, false, true, 0x3E, true);
    (void)S::timeouts();
    S::release();
}

// ---- the host ------------------------------------------------------------------

template <typename Host, typename Clock>
void i2c_v2_host_verbs() {
    using Setup = typename Host::Setup;
    Clock clock;
    (void)Host::init(clock);
    (void)Host::init(clock, Setup{.filters = {.analog = false, .digital = 2}, .internal_pull_up = true,
                                  .bus = StI2cBusTiming{300, 300, 100, 400}});
    (void)Host::init(clock, Host::Resource::kernel_clock(), StI2cFilters{.analog = true, .digital = 1});
    (void)Host::serves(16'000'000u);
    (void)Host::prepare(16'000'000u);
    Host::commit(16'000'000u);
    (void)Host::fail_over(16'000'000u);
    (void)Host::clock_lost();
    (void)Host::speed_ok(StI2cSpeed::fast_plus_1m);
    (void)Host::scl_hz(StI2cSpeed::fast_400k);
    (void)Host::timing_of(StI2cSpeed::standard_100k);
    (void)Host::kernel_hz();
    (void)Host::reference_hz();
    Host::fast_plus_drive(true);
    (void)Host::fast_plus_drive();
    (void)Host::idle();
    (void)Host::spurious_bus_errors();
    (void)Host::late_reads();
    (void)Host::unwedges();
    Host::claim_smba_pad(true);

    static_assert(std::is_trivially_copyable_v<typename Host::Request>);
    static_assert(typename Host::Request{}.engine == I2cEngine::interrupt);
    static uint8_t buf[8];
    typename Host::Request r{};
    r.addr = 0x50;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(buf));
    r.tx_len = 2;
    r.rx = lend<Lease::reply>(buf);
    r.rx_len = 4;
    r.speed = StI2cSpeed::fast_400k;
    (void)Host::start(r);
    // On a host with no engines the run-time refusal; a program's
    // compile-time check is has_dma.
    r.engine = I2cEngine::dma;
    (void)Host::start(r);
    (void)Host::isr();
    (void)Host::error_isr();
    (void)Host::dma_isr();
    (void)Host::status();
    (void)Host::lines_high();
    (void)Host::unstick();
    (void)Host::recover();
    Host::release();
}

/// A host on two engines: the same verbs, and the slots told apart.
template <typename EngineHost, typename Clock>
void i2c_v2_engine_host_verbs() {
    static_assert(EngineHost::has_dma);
    i2c_v2_host_verbs<EngineHost, Clock>();
}

// ---- the client ----------------------------------------------------------------

template <typename Client, typename Clock>
void i2c_v2_client_verbs() {
    using Setup = typename Client::Setup;
    Clock clock;
    (void)Client::init(clock, {.own = 0x2C}, StI2cSpeed::fast_plus_1m);
    (void)Client::init(clock, {.own = 0x2C5, .mode = StI2cAddressMode::ten_bit, .second = 0x40,
                               .second_mask = StI2cOa2Mask::low_2, .second_enable = true},
                       StI2cSpeed::fast_400k, Setup{}, true);
    (void)Client::kernel_hz();
    (void)Client::serves(16'000'000u);
    (void)Client::prepare(16'000'000u);
    Client::commit(16'000'000u);
    (void)Client::fail_over(16'000'000u);
    Client::general_call(true);
    (void)Client::byte_control(true);
    if constexpr (Client::Resource::has_auto_clear) {
        Client::auto_clear(true, true);
    }
    (void)Client::addressed();
    (void)Client::host_reads();
    (void)Client::matched_address();
    Client::answer_address();
    (void)Client::data_ready();
    (void)Client::take();
    (void)Client::data_wanted();
    Client::give(0x55);
    Client::flush();
    (void)Client::answer_byte(false);
    (void)Client::stop_seen();
    Client::clear_stop();
    (void)Client::host_nacked();
    Client::clear_nack();
    (void)Client::overrun();
    Client::clear_overrun();
    (void)Client::flags();
    Client::clear(StI2cClear::all);
    (void)Client::smbus_timeout_release();
    (void)Client::wake_from_stop(true);
    (void)Client::wake_from_stop();
    (void)Client::isr();
    (void)Client::error_isr();
    (void)Client::service();
    (void)Client::error_service();
    (void)Client::host_reads_last();
    Client::interrupt(StI2cInterrupt::addr, true);
    Client::release();
}

} // namespace i2c_v2_test
