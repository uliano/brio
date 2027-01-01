// test_st_timer_v1 (ch32vx03) - the suite of ST's general timer, versions 1,
// 2 and 3, on a CH32V203 or a CH32V303: version 1.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/timer_v1_suite.hpp; the driver under test is brio/st/timer_v1.hpp
// through this family's table (brio/ch32vx03/tim.hpp). This file states the
// timers' roles, the pads and the vectors; the clock, the counter and the
// console are the family's desk (test/st/desk_ch32vx03.hpp).
//
// THE WIRES, two nets, of six and four pads, and neither to anything else:
//
//   PB9 - PA6 - PA0 - PB6 - PB13 - PB12
//                             TIM4 channel 4 and TIM1 channel 1N to TIM3
//                             channel 1, TIM2 channel 1 and ETR (one pad),
//                             TIM4 channel 1 and TIM1's break
//   PB8 - PA7 - PA1 - PA8     TIM4 channel 3 and TIM1 channel 1 to TIM3 and
//                             TIM2 channel 2
//
// WHAT COMES OFF FIRST: what the board's own page keeps on these pads. A
// jumper from one net to the other sets two push-pull outputs against each
// other.
//
//   WeAct CH32V203C8   PA8-PA6 and PA8-PA7, PB0-PA3; the pair's wires on PB6,
//                      PB12 and PB13
//   WeAct CH32V303CB   PA8-PA6 and PA8-PA7; the pair's wires on PB6, PB12 and
//                      PB13
//   CH32V303VC board   PA6-PA1, PC6-PB8, PB12-PA15 and PB13-PB3, the KEY's
//                      jumper on PA0; the pair's wires on PB6 and PB0
//
// The first net may have a pull-up, as PB6 has one on the CH32V303VC board.
// PB0, TIM3's third input, goes nowhere: letter r holds it low by a pull-down.
//
// Letters a, b, g, h, o, p and t need no wire. The pads are those of column 0 of
// each timer (RM 10.2.11). PA0 is the KEY of a WeAct board, which ties it to
// 3.3 V: not pressed while the suite runs. The console is USART1 on PA9 (TX)
// and PA10 (RX), 115200 baud.
//
// build: boards = v203c6,v203c8,v303cb,v303vc
// build: groups = abcdefg,hijklmn,opqrstu
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_ch32vx03.hpp"
#include "../../../test/st/timer_v1_suite.hpp"
#include "ch32vx03/dma.hpp"
#include "ch32vx03/tim.hpp"

namespace {

using namespace brio;

struct Desk : Ch32vx03Desk {
    using Chip = Ch32vx03Timer;

    static constexpr uint8_t source = 4;
    static constexpr uint8_t meter = 3;
    static constexpr uint8_t counter = 2;
    static constexpr uint8_t pair = 1;
    static constexpr uint8_t advanced = 1;
    static constexpr uint8_t basic = tim_present(6) ? 6 : 2;
    static constexpr uint8_t twin_a = 0;   // no two timers share a line here
    static constexpr uint8_t twin_b = 0;
    static constexpr uint8_t watcher = 3;
    static constexpr uint8_t ruler = 0;

    /// TIM2's channel 1 and its ETR are one pad, so the first net carries both.
    static constexpr uint8_t wave = 3;
    static constexpr uint8_t gate = 3;
    static constexpr Pad source_wave = tim_channel_pad(source, 0, 3);
    static constexpr Pad source_wave2 = tim_channel_pad(source, 0, 2);
    static constexpr Pad source_gate = source_wave;
    static constexpr Pad source_1 = tim_channel_pad(source, 0, 0);
    static constexpr Pad meter_1 = tim_channel_pad(meter, 0, 0);
    static constexpr Pad meter_2 = tim_channel_pad(meter, 0, 1);
    static constexpr Pad meter_3 = tim_channel_pad(meter, 0, 2);
    static constexpr Pad counter_1 = tim_channel_pad(counter, 0, 0);
    static constexpr Pad counter_2 = tim_channel_pad(counter, 0, 1);
    static constexpr Pad counter_etr = tim_etr_pad(counter, 0);
    static constexpr Pad pair_out = tim_channel_pad(pair, 0, 0);
    static constexpr Pad pair_out_n = tim_complementary_pad(pair, 0, 0);
    static constexpr Pad pair_break = tim_break_pad(pair, 0);
    static constexpr Pad break_drive = source_wave;
    static constexpr PinSpeed speed = PinSpeed::fast;

    /// A pad with no function number: the columns are chosen in main().
    template <brio::Pad sel>
    struct TimerPad {
        static void claim(brio::PinSpeed s) { TimPad<sel>::claim(PinDrive::push_pull, s); }
        static void claim_input(brio::PinPull pull = brio::PinPull::none) { TimPad<sel>::claim_input(pull); }
        static void release() { TimPad<sel>::release(); }
    };

    /// No timer of this family reads another's channel inside the chip.
    static constexpr uint8_t inner_reader = 0;
    static constexpr uint8_t inner_code = 0;
    static constexpr uint8_t inner_source = 0;
    static constexpr Pad inner_pad = source_1;

    /// TIM3_UP's channel (RM table 11-5, 11-2); a channel is wired to its
    /// requests, so there is no request to name.
    using Burst = DmaTxEngine<1, 3, uint16_t>;
    static constexpr uint8_t burst_request = 0;
    static constexpr bool may_write_reserved = true;

    static constexpr TimTrigger link(uint8_t slave, uint8_t master) {
        return static_cast<TimTrigger>(tim_trigger_index_for(slave, master));
    }
    static constexpr uint32_t timer_hz(uint8_t n) { return tim_clock_hz(Clock{}, tim_bus(n) == Bus::pb2); }
};
static_assert(Desk::source_wave == Pad{'B', 9} && Desk::meter_1 == Pad{'A', 6} && Desk::counter_1 == Pad{'A', 0} &&
              Desk::counter_etr == Pad{'A', 0} && Desk::source_1 == Pad{'B', 6} && Desk::pair_out_n == Pad{'B', 13} &&
              Desk::pair_break == Pad{'B', 12});
static_assert(Desk::source_wave2 == Pad{'B', 8} && Desk::meter_2 == Pad{'A', 7} && Desk::counter_2 == Pad{'A', 1} &&
              Desk::pair_out == Pad{'A', 8} && Desk::meter_3 == Pad{'B', 0});
static_assert(tim_trigger_index_for(Desk::meter, Desk::source) != 0xFFu &&
              tim_trigger_index_for(Desk::meter, Desk::advanced) != 0xFFu &&
              tim_trigger_index_for(Desk::advanced, Desk::source) != 0xFFu &&
              tim_trigger_index_for(Desk::source, Desk::meter) != 0xFFu &&
              tim_trigger_index_for(Desk::watcher, Desk::counter) != 0xFFu);

using Suite = TimerV1Suite<Desk>;

} // namespace

// Which letter runs is a pointer's to say, so what a body reaches cannot be
// read in the image: on the CH32V303 the entry saves the float registers.
BRIO_CH32_VECTOR_FLOAT(tim4_handler) { Suite::isr(brio::Irq::tim4); }
BRIO_CH32_VECTOR_FLOAT(tim2_handler) { Suite::isr(brio::Irq::tim2); }
BRIO_CH32_VECTOR_FLOAT(tim6_handler) { Suite::isr(brio::Irq::tim6); }
BRIO_CH32_VECTOR_FLOAT(tim1_up_handler) { Suite::isr(brio::Irq::tim1_up); }
BRIO_CH32_VECTOR_FLOAT(tim1_cc_handler) { Suite::isr(brio::Irq::tim1_cc); }
BRIO_CH32_VECTOR_FLOAT(tim1_trg_com_handler) { Suite::isr(brio::Irq::tim1_trg_com); }
BRIO_CH32_VECTOR_FLOAT(tim1_brk_handler) { Suite::isr(brio::Irq::tim1_brk); }
BRIO_CH32_VECTOR_FLOAT(dma1_channel3_handler) { Suite::dma_isr(); }
BRIO_CH32_VECTOR(usart1_handler) { (void)Desk::Console::isr(); }
BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_timer_v1 - ST's timer, versions 1 to 3, on a CH32V203 or a CH32V303");
    (void)brio::Tim<1>::remap(0);
    (void)brio::Tim<2>::remap(0);
    (void)brio::Tim<3>::remap(0);
    (void)brio::Tim<4>::remap(0);
    Suite::letters();
    Desk::serve();
}
