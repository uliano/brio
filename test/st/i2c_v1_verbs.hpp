// The half of the I2C's family smoke units that is the same on every
// family: the driver of version 1 of ST's I2C block (brio/st/i2c_v1.hpp) with
// every verb instantiated. A family's test/family_<name>/ unit includes its own
// I2C header, checks its own table, and instantiates the templates below on
// its own types - its instances, a host and a client on its pads, its clock -
// so that the family's sweep compiles every verb on every device header. None
// of this runs: a unit compiles or it does not.
#pragma once

#include <stdint.h>

#include <type_traits>

#include "st/i2c_v1.hpp"
#include "util/i2c_bus.hpp"

namespace i2c_v1_test {

using namespace brio;

// ---- the resource --------------------------------------------------------------

template <typename S>
void i2c_v1_resource_verbs() {
    (void)S::regs();
    (void)S::dma_rx_request();
    (void)S::dma_tx_request();
    S::bus_clock(true);
    (void)S::bus_clock();
    S::reset();
    S::timing(I2cV1Timing{45, 225, 46});
    (void)S::timing();
    (void)S::filter(I2cV1Filter{.analog = false, .digital = 4});
    (void)S::filter();
    (void)S::addresses(I2cV1AddressConfig{.own = 0x41, .second = 0x42, .general_call = true});
    (void)S::addresses(I2cV1AddressConfig{.own = 0x123, .ten_bit = true});
    (void)S::holds_target();
    S::enable();
    (void)S::enabled();
    S::disable();
    S::pe_cycle();
    S::software_reset();
    S::start();
    (void)S::starting();
    S::stop();
    (void)S::stopping();
    S::ack(true);
    (void)S::acknowledging();
    S::pos(true);
    S::acknowledge_as(I2cV1Regs::Cr1::ack);
    S::general_call(false);
    S::no_stretch(true);
    S::smbus(I2cV1SmbusConfig{.enabled = true, .host = true, .arp = true});
    (void)S::smbus();
    S::alert(true);
    S::pec(true);
    (void)S::pec();
    S::pec_transfer();
    (void)S::pec_pending();
    (void)S::pec_value();
    S::dma(true, true);
    (void)S::data_address();
    S::data(0x5Au);
    (void)S::data();
    (void)S::status1();
    (void)S::status2();
    (void)S::flag(I2cV1Flag::byte_finished);
    (void)S::busy();
    (void)S::host();
    (void)S::transmitting();
    (void)S::second_address_matched();
    (void)S::general_call_matched();
    (void)S::smbus_host_matched();
    (void)S::smbus_default_matched();
    (void)S::clear_addr();
    S::clear_stopf();
    S::clear_errors(I2cV1Flag::errors);
    S::event_interrupt(true);
    S::buffer_interrupt(true);
    S::error_interrupt(true);
    S::control2(45, I2cV1Enable::all);
}

// ---- the host ------------------------------------------------------------------

template <typename Host, typename Clock>
void i2c_v1_host_verbs() {
    Clock clock;
    (void)Host::init(clock);
    (void)Host::init(clock, I2cV1HostConfig{.duty = I2cV1Duty::ratio_16_9,
                                            .standard_rise_ns = 400,
                                            .fast_rise_ns = 120,
                                            .filter = {.analog = true, .digital = 1},
                                            .internal_pull_up = true});
    (void)Host::serves(16'000'000u);
    (void)Host::prepare(16'000'000u);
    Host::commit(16'000'000u);
    (void)Host::fail_over(16'000'000u);
    (void)Host::clock_lost();
    (void)Host::speed_ok(I2cV1Speed::fast_400k);
    (void)Host::timing_of(I2cV1Speed::standard_100k);
    (void)Host::scl_hz(I2cV1Speed::standard_100k);
    (void)Host::reference_hz();
    (void)Host::digital_filter_max(I2cV1Speed::fast_400k);
    (void)Host::repeated_start_setup_at_risk(I2cV1Speed::standard_100k);
    (void)Host::idle();
    (void)Host::spurious_bus_errors();
    Host::clear_spurious_bus_errors();
    (void)Host::unwedges();
    Host::claim_smba_pad(true);

    static_assert(std::is_trivially_copyable_v<typename Host::Request>);
    // A Request naming nothing gets `interrupt`.
    static_assert(typename Host::Request{}.engine == I2cEngine::interrupt);
    static uint8_t buf[8];
    typename Host::Request r{};
    r.addr = 0x41;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(buf));
    r.tx_len = 2;
    r.rx = lend<Lease::reply>(static_cast<uint8_t*>(buf));
    r.rx_len = 4;
    r.speed = I2cV1Speed::fast_400k;
    (void)Host::start(r);
    // On a host with no engines the run-time refusal; a program's compile-time
    // check is has_dma.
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

// ---- the client ----------------------------------------------------------------

template <typename Client, typename Clock>
void i2c_v1_client_verbs() {
    Clock clock;
    (void)Client::init(clock, {.own = 0x2A});
    (void)Client::init(clock, {.own = 0x2A, .second = 0x2B}, true);
    (void)Client::init(clock, {.own = 0x2A5, .ten_bit = true},
                       I2cV1ClientConfig{.no_stretch = true, .filter = {.digital = 2}, .internal_pull_up = true});
    (void)Client::serves(16'000'000u);
    (void)Client::prepare(16'000'000u);
    Client::commit(16'000'000u);
    (void)Client::addressed();
    (void)Client::answer_address();
    (void)Client::second_address_matched();
    (void)Client::general_call_matched();
    (void)Client::data_ready();
    (void)Client::take();
    (void)Client::data_wanted();
    Client::give(0x33u);
    Client::acknowledge(true);
    (void)Client::flush();
    (void)Client::stop_seen();
    Client::clear_stop();
    (void)Client::host_nacked();
    Client::clear_nack();
    (void)Client::overrun();
    Client::clear_overrun();
    (void)Client::flags();
    (void)Client::service();
    (void)Client::error_service();
    (void)Client::host_reads();
    Client::release();
}

} // namespace i2c_v1_test
