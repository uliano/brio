// The half of the DAC's family smoke units that is the same on every
// family: the driver of versions 2, 4, 6 and 7 of ST's digital-to-analog
// converter (brio/st/dac_v2.hpp) with every verb instantiated, and the
// checks of its pure arithmetic. Each family's test/family_<name>/dac.cpp
// includes its own DAC header, checks its own table and calls the templates
// below on its converters, so that the family's sweep compiles every verb on
// every device header. None of this runs: a unit compiles or it does not.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "st/dac_v2.hpp"

namespace dac_v2_test {

using namespace brio;

// ---- the wave generators' reach: 2^(code + 1) - 1, twelve bits at most --------------

static_assert(dac_wave_amplitude(0) == 1u && dac_wave_amplitude(3) == 15u && dac_wave_amplitude(11) == 4095u &&
              dac_wave_amplitude(15) == 4095u);

// ---- the modes of versions 4, 6 and 7 -------------------------------------------------

static_assert(dac_mode_drives_pin(DacV4Mode::pin_buffered) && !dac_mode_drives_pin(DacV4Mode::internal_unbuffered));
static_assert(dac_mode_buffered(DacV4Mode::pin_and_internal_buffered) && !dac_mode_buffered(DacV4Mode::pin_unbuffered));
static_assert(dac_mode_sample_hold(DacV4Mode::sample_hold_pin_buffered) &&
              !dac_mode_sample_hold(DacV4Mode::internal_unbuffered));

// ---- the interface's rate, at and beside its two limits ---------------------------------

static_assert(dac_hfsel(79'999'999u) == 0u && dac_hfsel(80'000'000u) == 1u);
static_assert(dac_hfsel(159'999'999u) == 1u && dac_hfsel(160'000'000u) == 2u);
static_assert(dac_update_cycles(16'000'000u) == 3u && dac_update_cycles(100'000'000u) == 5u &&
              dac_update_cycles(250'000'000u) == 7u);

/// What every version has.
template <typename Dac, typename Clock>
void common_verbs(const typename Dac::Config& c, typename Dac::Wave w) {
    static_assert(Dac::steps == 4096u);
    static_assert(Dac::channel_valid(0) && !Dac::channel_valid(Dac::channels));
    if constexpr (!requires { Dac::update_cycles(Clock{}); }) {
        Dac::init();
    }
    (void)Dac::init(Clock{});
    (void)Dac::irq();
    (void)Dac::regs().CR;
    Dac::bus_clock(true);
    (void)Dac::bus_clock();
    Dac::reset();
    (void)Dac::config_valid(c);
    (void)Dac::configure(0, c);
    (void)Dac::config(0);
    (void)Dac::enable(0, true);
    (void)Dac::enabled(0);
    (void)Dac::wave(0, w);
    (void)Dac::wave(0);
    (void)Dac::write(0, 2048);
    (void)Dac::write_left(0, 0x8000);
    (void)Dac::write8(0, 128);
    (void)Dac::write_dual(1, 2);
    (void)Dac::write_dual_left(0x1000, 0xFFF0);
    (void)Dac::write_dual8(1, 2);
    (void)Dac::code(0);
    (void)Dac::output(0);
    (void)Dac::trigger(0);
    Dac::trigger_both();
    (void)Dac::calibrating(0);
    (void)Dac::flags();
    Dac::clear_flags(Dac::Flag::underrun(0));
    (void)Dac::underrun(0);
    (void)Dac::clear_underrun(0);
    (void)Dac::interrupts(0, true);
    (void)Dac::isr();
    (void)Dac::data_address_12r(0);
    (void)Dac::data_address_12l(0);
    (void)Dac::data_address_8r(0);
    (void)Dac::data_address_dual_12r();
    (void)Dac::stop_dma(0);
    Dac::release();
}

/// A converter with pads.
template <typename Dac>
void pad_verbs() {
    (void)Dac::claim_pad(uint8_t{0});
    Dac::template claim_pad<typename Dac::Out1>();
    (void)Dac::release_pad(uint8_t{0});
    Dac::template release_pad<typename Dac::Out1>();
}

/// Versions 4, 6 and 7: sample-and-hold and the buffer's trimming.
template <typename Dac, typename Clock>
void mode_verbs() {
    (void)Dac::sample_hold(0, 10, 60, 4);
    (void)Dac::busy(0);
    (void)Dac::trim(0);
    (void)Dac::set_trim(0, 10);
    (void)Dac::calibration_mode(0, true);
    (void)Dac::calibration_flag(0);
    (void)Dac::calibrate(Clock{}, 0);
}

/// Versions 6 and 7: the interface's rate, the ready flag, samples by twos.
template <typename Dac, typename Clock>
void rate_verbs() {
    static_assert(Dac::update_cycles(Clock{}) >= 3u);
    (void)Dac::ready(0);
    (void)Dac::write_double(0, 1, 2);
    (void)Dac::output_is_b(0);
}

/// Version 7: the sawtooth.
template <typename Dac, typename Sawtooth>
void sawtooth_verbs(const Sawtooth& s) {
    (void)Dac::sawtooth(0, s);
    (void)Dac::step(0);
}

/// A stream over a loop engine, where the family's table takes one.
template <typename Dac, uint8_t ch, typename Engine, size_t N>
void stream_verbs(const uint32_t (&table)[N]) {
    (void)Dac::template claim_stream<ch, Engine>(table);
}

}   // namespace dac_v2_test
