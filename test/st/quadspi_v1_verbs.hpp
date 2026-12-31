/*
 * quadspi_v1_verbs.hpp
 *
 * Every verb of ST's Quad-SPI driver, version 1, named once over one
 * family's `Quadspi`: what a family's compile unit instantiates
 * (test/family_stm32f4/quadspi.cpp, test/family_stm32g4/quadspi.cpp), and the
 * vocabulary's arithmetic, checked once for all.
 */

#pragma once

#include <stdint.h>

#include "st/quadspi_v1.hpp"

namespace brio::quadspi_v1_verbs {

inline constexpr QspiCommand fast_read{.instruction = 0x0B, .address_lines = QspiLines::one, .dummy_cycles = 8,
                                       .data_lines = QspiLines::one};
inline constexpr QspiCommand quad_read{.instruction = 0xEB, .address_lines = QspiLines::four, .dummy_cycles = 10,
                                       .data_lines = QspiLines::four};
inline constexpr QspiCommand page_program{.instruction = 0x02, .address_lines = QspiLines::one,
                                          .data_lines = QspiLines::one};
inline constexpr QspiCommand read_status{.instruction = 0x05, .data_lines = QspiLines::one};
inline constexpr QspiCommand write_enable{.instruction = 0x06};
inline constexpr QspiConfig sixteen_megabytes{.prescaler = 1, .fifo_threshold = 4, .address_bits = 24,
                                              .cs_high_cycles = 5};

// The chapter's rules on a command (13.3.3).
static_assert(qspi_command_ok(fast_read) && qspi_command_ok(quad_read) && qspi_command_ok(write_enable));
static_assert(!qspi_command_ok(QspiCommand{.instruction_lines = QspiLines::none}), "at least one phase");
static_assert(!qspi_command_ok(QspiCommand{.instruction_lines = QspiLines::none, .dummy_cycles = 8}),
              "and dummy cycles are not one");
static_assert(qspi_command_ok(QspiCommand{.instruction_lines = QspiLines::none, .address_lines = QspiLines::one}));
static_assert(qspi_command_ok(QspiCommand{.instruction_lines = QspiLines::none, .alternate_lines = QspiLines::one}));
static_assert(qspi_command_ok(QspiCommand{.instruction_lines = QspiLines::none, .data_lines = QspiLines::one}));
static_assert(!qspi_command_ok(QspiCommand{.dummy_cycles = 32}) && qspi_command_ok(QspiCommand{.dummy_cycles = 31}),
              "DCYC is five bits");
static_assert(!qspi_read_needs_turnaround(quad_read) && !qspi_read_needs_turnaround(read_status) &&
              qspi_read_needs_turnaround(QspiCommand{.data_lines = QspiLines::two}) &&
              qspi_read_needs_turnaround(QspiCommand{.data_lines = QspiLines::four}));

// The configuration's fields, over either FIFO.
static_assert(quadspi_v1_config_ok(sixteen_megabytes, 32) && quadspi_v1_config_ok(sixteen_megabytes, 16));
static_assert(!quadspi_v1_config_ok(QspiConfig{.fifo_threshold = 0}, 32));
static_assert(!quadspi_v1_config_ok(QspiConfig{.fifo_threshold = 33}, 32) &&
              quadspi_v1_config_ok(QspiConfig{.fifo_threshold = 32}, 32));
static_assert(!quadspi_v1_config_ok(QspiConfig{.fifo_threshold = 17}, 16) &&
              quadspi_v1_config_ok(QspiConfig{.fifo_threshold = 16}, 16));
static_assert(!quadspi_v1_config_ok(QspiConfig{.address_bits = 0}, 32) &&
              !quadspi_v1_config_ok(QspiConfig{.address_bits = 33}, 32) &&
              quadspi_v1_config_ok(QspiConfig{.address_bits = 32}, 32));
static_assert(!quadspi_v1_config_ok(QspiConfig{.cs_high_cycles = 0}, 32) &&
              !quadspi_v1_config_ok(QspiConfig{.cs_high_cycles = 9}, 32) &&
              quadspi_v1_config_ok(QspiConfig{.cs_high_cycles = 8}, 32));

// The arithmetic: HCLK / (PRESCALER + 1), the smallest divisor under a
// ceiling, the deselect time in cycles, the size in address bits.
static_assert(qspi_clock_hz(180'000'000u, 0) == 180'000'000u && qspi_clock_hz(180'000'000u, 3) == 45'000'000u);
static_assert(qspi_prescaler_for(180'000'000u, 133'000'000u) == 1u && qspi_prescaler_for(180'000'000u, 54'000'000u) == 3u &&
              qspi_prescaler_for(180'000'000u, 180'000'000u) == 0u && qspi_prescaler_for(180'000'000u, 0u) == 255u &&
              qspi_prescaler_for(180'000'000u, 1u) == 255u);
static_assert(qspi_cs_high_cycles_for(90'000'000u, 50u) == 5u, "50 ns at 90 MHz is 4.5 cycles, so 5");
static_assert(qspi_cs_high_cycles_for(90'000'000u, 20u) == 2u && qspi_cs_high_cycles_for(90'000'000u, 0u) == 1u);
static_assert(qspi_cs_high_cycles_for(160'000'000u, 50u) == 8u && qspi_cs_high_cycles_for(180'000'000u, 50u) == 0u,
              "nine cycles do not fit the field");
static_assert(qspi_address_bits(16u * 1024u * 1024u) == 24u && qspi_address_bits(4096ull * 1024u * 1024u) == 32u &&
              qspi_address_bits(8192ull * 1024u * 1024u) == 0u && qspi_address_bits(3u * 1024u * 1024u) == 0u &&
              qspi_address_bits(0u) == 0u);

template <typename Q>
void every_verb(uint8_t* buf, uint32_t& status) {
    using Ccr = typename Q::Ccr;
    static_assert(Q::ccr_word(write_enable, Ccr::indirect_write) == 0x0000'0106u);
    static_assert(Q::ccr_word(quad_read, Ccr::memory_mapped) == 0x0F28'2DEBu);
    (void)Q::template init<sixteen_megabytes>();
    (void)Q::init(sixteen_megabytes);
    Q::clock(true);
    (void)Q::clock();
    (void)Q::enabled();
    (void)Q::prescaler();
    (void)Q::address_bits();
    (void)Q::cs_high_cycles();
    (void)Q::fifo_threshold();
    (void)Q::busy();
    (void)Q::fifo_level();
    (void)Q::transfer_complete();
    (void)Q::transfer_error();
    (void)Q::status_match();
    (void)Q::fifo_threshold_reached();
    (void)Q::timed_out();
    Q::clear_flags();
    (void)Q::abort();
    Q::interrupts({.transfer_complete = true});
    (void)Q::isr();
    (void)Q::command(write_enable);
    (void)Q::write(page_program, 0, buf, 16);
    (void)Q::read(fast_read, 0, buf, 16);
    (void)Q::read(quad_read, 0, buf, 16);
    (void)Q::poll(read_status, 0, 1, 0x01u, 0x00u, 16, false, status);
    (void)Q::map(quad_read);
    (void)Q::mapped();
    (void)Q::window();
    (void)Q::unmap();
    Q::reset_block();
    Q::release();
}

} // namespace brio::quadspi_v1_verbs
