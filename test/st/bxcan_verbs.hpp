// The half of the bxCAN's family smoke units that is the same on every
// family: the driver of ST's bxCAN (brio/st/bxcan.hpp) with every verb
// instantiated, and the checks of its arithmetic - the frame's limits, the
// bit timing, the filter words - pinned against the manual's figures. A
// family's test/family_<name>/can.cpp includes its own CAN header, checks
// its own table, and instantiates the templates below on its instances and
// its pads. None of this runs: a unit compiles or it does not. Section and
// figure numbers are RM0090's.
#pragma once

#include <stdint.h>

#include "st/bxcan.hpp"

namespace bxcan_test {

using namespace brio;

// ---- the vocabulary ----------------------------------------------------------------

static_assert(can_std_id_max == 0x7FFu && can_ext_id_max == 0x1FFFFFFFu);
static_assert(can_frame_valid(CanFrame{0x7FF, false, false, 8, {}, 0, 0}));
static_assert(!can_frame_valid(CanFrame{0x800, false, false, 0, {}, 0, 0}), "twelve bits standard");
static_assert(can_frame_valid(CanFrame{0x1FFFFFFF, true, false, 0, {}, 0, 0}));
static_assert(!can_frame_valid(CanFrame{0x20000000, true, false, 0, {}, 0, 0}));
static_assert(!can_frame_valid(CanFrame{0, false, false, 9, {}, 0, 0}), "eight bytes at most");

// ---- the bit timing ------------------------------------------------------------------

static_assert(can_timing_quanta(CanTiming{1, 12, 2, 2}) == 15u, "1 + TS1 + TS2");
static_assert(can_sample_point_of(CanTiming{1, 12, 2, 2}) == 866u, "13 of 15 quanta");
static_assert(can_sample_point_of(CanTiming{1, 13, 2, 2}) == 875u, "14 of 16 - exactly 87.5%");
static_assert(can_timing_valid(CanTiming{1024, 16, 8, 4}), "the widest legal timing");
static_assert(!can_timing_valid(CanTiming{1025, 16, 8, 4}), "BRP is ten bits");
static_assert(!can_timing_valid(CanTiming{1, 17, 8, 4}), "TS1 is four bits");
static_assert(!can_timing_valid(CanTiming{1, 16, 9, 4}), "TS2 is three bits");
static_assert(!can_timing_valid(CanTiming{1, 16, 8, 5}), "SJW is two bits");
static_assert(!can_timing_valid(CanTiming{1, 16, 2, 3}), "SJW may not exceed TS2");
static_assert(!can_timing_valid(CanTiming{}), "an empty timing is not a timing");

// The four classic rates from 45 MHz, each EXACT and each within 1.5% of
// the 87.5% sample point the CiA recommends.
static_assert(can_timing_valid(can_timing_for(45'000'000u, 1'000'000u)));
static_assert(can_bitrate_of(45'000'000u, can_timing_for(45'000'000u, 1'000'000u)) == 1'000'000u);
static_assert(can_bitrate_of(45'000'000u, can_timing_for(45'000'000u, 500'000u)) == 500'000u);
static_assert(can_bitrate_of(45'000'000u, can_timing_for(45'000'000u, 250'000u)) == 250'000u);
static_assert(can_bitrate_of(45'000'000u, can_timing_for(45'000'000u, 125'000u)) == 125'000u);
static_assert(can_sample_point_of(can_timing_for(45'000'000u, 500'000u)) >= 860u &&
              can_sample_point_of(can_timing_for(45'000'000u, 500'000u)) <= 890u);

// The same from 42 MHz and from 25 MHz.
static_assert(can_bitrate_of(42'000'000u, can_timing_for(42'000'000u, 500'000u)) == 500'000u);
static_assert(can_bitrate_of(25'000'000u, can_timing_for(25'000'000u, 125'000u)) == 125'000u);

// AN EXACT RATE OR NOTHING. 45 MHz cannot make 800 kbit/s with any legal
// quanta count, and the search says so instead of rounding.
static_assert(!can_timing_valid(can_timing_for(45'000'000u, 800'000u)));
static_assert(!can_timing_valid(can_timing_for(0u, 500'000u)));
static_assert(!can_timing_valid(can_timing_for(45'000'000u, 0u)));

// A sample point the caller names is honoured where the segments allow it.
static_assert(can_sample_point_of(can_timing_for(45'000'000u, 500'000u, 750u)) <= 800u);

static_assert(can_frame_bits(0, false) == 44u && can_frame_bits(8, false) == 108u);
static_assert(can_frame_bits(8, true) == 128u, "figure 347: 64 + 8N with an extended identifier");

// ---- the filter words ------------------------------------------------------------------

// Figure 342's 32-bit mapping: the standard identifier at the top, IDE in
// bit 2 and RTR in bit 1.
static_assert(can_filter32(0x123u, false, false) == (0x123u << 21));
static_assert(can_filter32(0x123u, false, true) == ((0x123u << 21) | 0x2u));
static_assert(can_filter32(0x1FFFFFFFu, true, false) == ((0x1FFFFFFFu << 3) | 0x4u));
static_assert(can_filter32(0u, true, true) == 0x6u);
static_assert(can_filter32_flags_mask(true, true) == 0x6u);
static_assert(can_filter32_flags_mask(true, false) == 0x4u);

// The 16-bit mapping: eleven identifier bits at the top, then RTR, IDE and
// the three extended bits a half filter can see.
static_assert(can_filter16(0x123u, false, false) == (0x123u << 5));
static_assert(can_filter16(0x123u, false, true) == ((0x123u << 5) | (1u << 4)));
static_assert(can_filter16(0x1FFFFFFFu, true, false) == 0xFFEFu,
              "eleven ones, RTR clear, IDE set, three ones");
static_assert(can_filter16(0x1FFFFFFFu, true, true) == 0xFFFFu, "and RTR set fills the word");
static_assert(can_filter16_pair(0x1234u, 0xABCDu) == 0xABCD1234u);

constexpr CanFilter all = can_filter_accept_all(0);
static_assert(all.bank == 0 && all.fifo == 0 && all.r1 == 0 && all.r2 == 0 && all.active);
static_assert(all.scale == CanFilterScale::single32 && all.mode == CanFilterMode::mask);

// ---- the verbs ---------------------------------------------------------------------

template <typename Bus, BxcanPins bus_pads>
void block_verbs() {
    Bus::clock(true);
    (void)Bus::clock();
    Bus::reset_block();
    Bus::filter_clock(true);
    (void)Bus::filter_clock();
    (void)Bus::regs().MCR;
    (void)Bus::filter_regs().FMR;
    Bus::template claim_pads<bus_pads>();
    Bus::template claim_rx_pad<bus_pads.rx>();

    (void)Bus::init_mode(true);
    (void)Bus::in_init();
    (void)Bus::in_sleep();
    (void)Bus::in_normal();
    (void)Bus::sleep(false);
    Bus::master_reset();
    (void)Bus::options(CanOptions{.auto_bus_off = true, .no_retransmit = true});
    (void)Bus::options().auto_bus_off;

    constexpr CanTiming t = can_timing_for(45'000'000u, 500'000u);
    (void)Bus::timing(t, true, true);
    (void)Bus::timing().brp;
    (void)Bus::loopback();
    (void)Bus::silent();
    (void)Bus::start();
}

template <typename Bus>
void transfer_verbs() {
    CanFrame f{};
    f.id = 0x123;
    f.length = 8;
    (void)Bus::transmit(f);
    (void)Bus::mailbox_empty(0);
    (void)Bus::next_mailbox();
    (void)Bus::free_mailboxes();
    (void)Bus::lowest_priority(2);
    (void)Bus::abort(0);
    (void)Bus::result(1).ok;
    (void)Bus::clear_result(1);

    (void)Bus::pending(0);
    (void)Bus::full(1);
    (void)Bus::overrun(0);
    Bus::clear_full(0);
    Bus::clear_overrun(1);
    (void)Bus::peek(0);
    (void)Bus::receive(1);
    (void)Bus::release(0);

    // A mailbox and a FIFO the block has not got: every verb answers, none
    // of them reaches past the register file.
    (void)Bus::mailbox_empty(7);
    (void)Bus::abort(7);
    (void)Bus::clear_result(7);
    (void)Bus::peek(2);
    (void)Bus::release(2);
}

template <typename Bus>
void error_and_interrupt_verbs() {
    (void)Bus::tec();
    (void)Bus::rec();
    (void)Bus::error_warning();
    (void)Bus::error_passive();
    (void)Bus::bus_off();
    (void)Bus::last_error();
    (void)Bus::error_state();
    (void)Bus::error_counters().transmit;
    Bus::mark_error();
    (void)Bus::request_bus_off_recovery();

    (void)Bus::rx_level();
    (void)Bus::last_sample();
    (void)Bus::receiving();
    (void)Bus::transmitting();
    (void)Bus::error_flag();
    (void)Bus::wakeup_flag();
    (void)Bus::sleep_ack_flag();
    Bus::clear_error_flag();
    Bus::clear_wakeup_flag();
    Bus::clear_sleep_ack_flag();

    Bus::interrupt(CanInterrupt::fifo0_pending, true);
    (void)Bus::interrupt(CanInterrupt::fifo0_pending);
    Bus::interrupt(CanInterrupt::bus_off, true);
    Bus::interrupt(CanInterrupt::wakeup, true);
    Bus::interrupts_off();

    const auto tx = Bus::tx_isr();
    (void)tx.mailbox[0].ok;
    const auto rx = Bus::rx_isr(0);
    (void)rx.pending;
    (void)Bus::rx_isr(2).pending;
    const auto sce = Bus::sce_isr();
    (void)sce.bus_off;
    (void)sce.last_error;
}

template <typename Bus>
void filter_verbs() {
    (void)Bus::filter_init(true);
    (void)Bus::filter_initializing();
    (void)Bus::start_bank(14);
    (void)Bus::start_bank();
    (void)Bus::first_bank();
    (void)Bus::bank_limit();
    (void)Bus::bank_ok(0);
    (void)Bus::filter(can_filter_accept_all(0));
    (void)Bus::filter(CanFilter{1, CanFilterScale::dual16, CanFilterMode::list, 1,
                                can_filter16_pair(can_filter16(0x100u, false, false),
                                                  can_filter16(0x101u, false, false)),
                                can_filter16_pair(can_filter16(0x102u, false, false),
                                                  can_filter16(0x103u, false, false)),
                                true});
    (void)Bus::filter(0);
    (void)Bus::filter_active(0, false);
    (void)Bus::filter_active(0);
    (void)Bus::filters_off();
    (void)Bus::filter_init(false);

    // A bank past the block's end is refused rather than written.
    (void)Bus::filter(can_filter_accept_all(28));
    (void)Bus::filter(200);
    Bus::release_instance();
}

template <typename Bus, BxcanPins bus_pads>
void every_verb() {
    block_verbs<Bus, bus_pads>();
    transfer_verbs<Bus>();
    error_and_interrupt_verbs<Bus>();
    filter_verbs<Bus>();
}

} // namespace bxcan_test
