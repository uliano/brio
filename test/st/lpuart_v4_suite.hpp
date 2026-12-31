/*
 * lpuart_v4_suite.hpp
 *
 * The test suite of ST's low-power UART, version 4 (brio/st/lpuart_v4.hpp),
 * for every chip that carries the block and for its model on a PC. It judges
 * what is the LPUART's own (RM0444 chapter 34, RM0440 chapter 41, RM0481
 * chapter 57): its divisor of twenty bits, what it does not have, and that
 * the fields, the flags and the transport it shares with the USART
 * (test/st/usart_v4_suite.hpp) work on it as they do there.
 *
 * ONE PAD AND NO WIRE. The instance runs in single-wire mode (34.4.11): its
 * TX pad is its receiver's input too, so it hears each frame it sends.
 *
 * THE DESK is the USART suite's, with these members more:
 *
 *     using LowPower = ...;                                   // the chip's table of its LPUARTs
 *     static constexpr uint8_t low_power = 1;                 // the instance
 *     static constexpr LowPower::PinSel low_power_wire{...};  // its TX pad, free
 *     using LowPowerTx = ..., LowPowerRx = ...;               // DMA engines, or LowPower::NoEngine
 *
 * Its bus clock runs at Clock::hz. The program binds LpuartV4Suite::isr() to
 * its vector and dma_isr() to its channels'. The letters are digits, so that
 * they stand in one menu with the USART's.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <optional>

#include "st/lpuart_v4.hpp"

#include "usart_v4_tools.hpp"

namespace brio {

template <typename Desk>
class LpuartV4Suite : UsartV4Tools<Desk> {
    using Tools = UsartV4Tools<Desk>;
    using typename Tools::Flow;
    using typename Tools::Got;
    using typename Tools::Instant;
    using typename Tools::Lapse;
    using Tools::byte;
    using Tools::errors;
    using Tools::hz;
    using Tools::lapse;
    using Tools::patience;
    using Tools::pause;
    using Tools::rise;
    using Tools::say;
    using Tools::timed;
    using Tools::us;
    using Tools::wait;

    using C = typename Desk::LowPower;
    using Regs = LpuartV4Regs;
    using Cr1 = Regs::Cr1;
    using Cr2 = Regs::Cr2;
    using Cr3 = Regs::Cr3;
    using L = LpuartV4<C, Desk::low_power>;
    static constexpr UsartV4Pins<typename C::PinSel> wire{.tx = Desk::low_power_wire, .rx = {}};
    using Wire = typename C::template Pad<Desk::low_power_wire>;
    static constexpr bool engines = Desk::LowPowerTx::present;

    /// A bit time in cycles, and the divisor that gives it: 256 of its steps are
    /// one cycle of the kernel clock (34.4.7).
    static constexpr uint32_t bit = 512;
    static constexpr uint32_t streamed = 1024;
    static constexpr uint32_t frame_limit = 60u * bit + us(200);
    static constexpr uint32_t div(uint32_t cycles_a_bit) { return 256u * cycles_a_bit; }

public:
    LpuartV4Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('1', "LPUART: the registers, and what the block does not have", registers);
        b.letter('2', "LPUART: its divisor, in arithmetic and on the wire", divisor);
        b.letter('3', "LPUART: frames, errors, FIFO and silence, on one wire", frames);
        b.letter('4', "LPUART: the transport", transport);
    }

    static void isr() { body_(); }
    static void dma_isr() { dma_body_(); }

private:
    static void nothing() {}
    static inline void (*volatile body_)() = nothing;
    static inline void (*volatile dma_body_)() = nothing;

    static void verdict(const char* name, bool ok) { Desk::bench.verdict(name, ok); }

    template <typename More>
    static bool open(const UsartV4Line& line, More more) {
        const bool ok = Tools::template open<L, wire>(line, [&] { return L::half_duplex(true) && more(); });
        Tools::template quiet<L>(line.brr / 256u * usart_prescaler_divisor(line.prescaler));
        return ok;
    }
    static bool open(const UsartV4Line& line) {
        return open(line, [] { return true; });
    }
    static void close() { Tools::template close<L, wire>(); }
    /// A word sent, and heard.
    static Got echo(uint16_t v) {
        return Tools::template put<L>(v, frame_limit) ? Tools::template get<L>(frame_limit) : Got{};
    }
    /// Every character out, and heard back: a bit more than TC, because the
    /// receiver tells a character at the end of its stop bit or a little after
    /// (to 5/64 of a bit on the USART beside it, docs/st/usart_v4.md, "The
    /// receiver's deferred report"; the LPUART's instant was not measured).
    static bool sent_all() {
        const bool sent = wait([] { return L::flag(UsartFlag::tc); }, 12u * frame_limit);
        pause(bit);
        return sent;
    }

    // =============================================================================
    // 1 - the registers
    // =============================================================================

    struct Words {
        uint32_t cr1, cr2, cr3, brr, presc;
        bool operator==(const Words&) const = default;
    };
    static void wrote(const char* what, const Words& expected) {
        auto& r = L::regs();
        const uint32_t cr1 = r.CR1, cr2 = r.CR2, cr3 = r.CR3, brr = r.BRR, presc = r.PRESC;
        const Words w{cr1, cr2, cr3, brr, presc};
        verdict(what, w == expected);
        if (!(w == expected)) {
            say("CR1 ", hex(cr1), " CR2 ", hex(cr2), " CR3 ", hex(cr3), " BRR ", hex(brr), " PRESC ", hex(presc));
        }
    }

    static void registers() {
        L::bus_clock(true);
        L::reset();
        constexpr Words reset{Cr1::reg.reset, Cr2::reg.reset, Cr3::reg.reset, Regs::Brr::reg.reset, Regs::Presc::reg.reset};
        wrote("after a reset pulse every control register holds its reset value", reset);
        bool ok = L::configure({.bits = UartBits::nine, .parity = UartParity::odd, .stop_bits = 2}, 0xA'BCDE);
        Words w = reset;
        w.cr1 = Cr1::te | Cr1::re | Cr1::m0 | Cr1::pce | Cr1::ps;
        w.cr2 = Cr2::stop.of(2);
        w.brr = 0xA'BCDE;
        wrote("configure(): 9 bits, odd parity, 2 stop bits, a divisor of twenty bits", w);
        ok = L::overrun_disable(true) && L::prescaler(UsartPrescaler::div16) && L::msb_first(true) && ok;
        ok = L::configure({.bits = UartBits::seven, .parity = UartParity::even}, 0x300) && ok;
        w.cr1 = Cr1::te | Cr1::re | Cr1::m1 | Cr1::pce;
        w.cr2 = 0;
        w.brr = 0x300;
        wrote("configure(): 7 bits, even parity, nothing left of the frame before", w);
        ok = L::fifo(true) && L::fifo_thresholds(UartFifoThreshold::seven_eighths, UartFifoThreshold::half) &&
             L::prescaler(UsartPrescaler::div32) && L::swap(true) && L::invert(true, true, true) && L::msb_first(true) &&
             L::half_duplex(true) && L::overrun_disable(true) &&
             L::driver_enable({.assertion = 5, .deassertion = 30, .active_low = true}) && L::flow_control(true, true) &&
             L::mute_mode({.wake = MuteWake::address_mark, .address_7bit = true, .address = 0x3C}) &&
             L::wake_from_stop(UsartWakeSource::start_bit) && ok;
        w.cr1 |= Cr1::fifoen | Cr1::deat.of(5) | Cr1::dedt.of(30) | Cr1::mme | Cr1::wake | Cr1::uesm;
        w.cr2 = Cr2::swap | Cr2::txinv | Cr2::rxinv | Cr2::datainv | Cr2::msbfirst | Cr2::addm7 | Cr2::add.of(0x3C);
        w.cr3 = Cr3::rxftcfg.of(4) | Cr3::txftcfg.of(2) | Cr3::hdsel | Cr3::ovrdis | Cr3::dem | Cr3::dep | Cr3::rtse |
                Cr3::ctse | Cr3::wufie | Cr3::wus.of(2);
        w.presc = 8;
        wrote("every verb the block has", w);
        verdict("none refused, and they read back", ok && L::fifo() && L::swap() && L::half_duplex() && !L::oversampling() &&
                                                         L::prescaler() == UsartPrescaler::div32 && L::brr() == 0x300u);
        L::set_brr(0xC'1234);
        const bool twenty = L::brr() == 0xC'1234u;
        L::set_brr(0x300);
        verdict("the divisor alone, its twenty bits", twenty && L::brr() == 0x300u);
        // A second value over the first, each code without a bit the first one had.
        ok = L::fifo_thresholds(UartFifoThreshold::three_quarters, UartFifoThreshold::quarter) &&
             L::wake_from_stop(UsartWakeSource::address_match) && L::prescaler(UsartPrescaler::div6) &&
             L::driver_enable({.assertion = 10, .deassertion = 1, .active_low = true}) && ok;
        w.cr1 = (w.cr1 & ~(Cr1::deat | Cr1::dedt)) | Cr1::deat.of(10) | Cr1::dedt.of(1);
        w.cr3 = (w.cr3 & ~(Cr3::rxftcfg | Cr3::txftcfg | Cr3::wus)) | Cr3::rxftcfg.of(3) | Cr3::txftcfg.of(1);
        w.presc = 3;
        wrote("a second value over each leaves nothing of the first", w);
        ok = L::fifo(false) && L::swap(false) && L::invert(false, false, false) && L::msb_first(false) &&
             L::half_duplex(false) && L::overrun_disable(false) && L::driver_enable_off() && L::flow_control(false, false) &&
             L::mute_mode_off() && L::wake_from_stop(UsartWakeSource::none) && L::prescaler(UsartPrescaler::div1) &&
             L::character_match(0x0D) && ok;
        w.cr1 &= ~(Cr1::fifoen | Cr1::mme | Cr1::uesm);
        w.cr2 = Cr2::addm7 | Cr2::add.of(0x0D);
        w.cr3 = Cr3::rxftcfg.of(3) | Cr3::txftcfg.of(1) | Cr3::dep;
        w.presc = 0;
        wrote("each taken back leaves the others", w);
        verdict("there is no oversampling and no choice of samples to have (34.4.6)",
                !L::oversampling(true) && L::oversampling(false) && !L::one_bit_sampling(true) && L::one_bit_sampling(false));
        L::enable(true);
        const bool taken = L::configure({}, 0x400) || L::fifo(true) ||
                           L::fifo_thresholds(UartFifoThreshold::half, UartFifoThreshold::half) ||
                           L::prescaler(UsartPrescaler::div2) || L::swap(true) || L::invert(true, true, true) ||
                           L::msb_first(true) || L::half_duplex(true) || L::overrun_disable(true) || L::driver_enable({}) ||
                           L::driver_enable_off() || L::flow_control(true, true) || L::mute_mode({}) || L::mute_mode_off() ||
                           L::character_match(1) || L::wake_from_stop(UsartWakeSource::start_bit);
        w.cr1 |= Cr1::ue;
        verdict("with UE set every verb of a locked field refuses", !taken);
        wrote("and none of them writes", w);
        L::enable(false);
        verdict("no such threshold, prescaler or driver time",
                !L::fifo_thresholds(static_cast<UartFifoThreshold>(6), UartFifoThreshold::half) &&
                    !L::prescaler(static_cast<UsartPrescaler>(12)) && !L::driver_enable({.deassertion = 32}) &&
                    !L::configure({.stop_bits = 3}, 0x400));
        L::reset();
        wrote("a reset pulse takes all of it back", reset);
        L::bus_clock(false);
    }

    // =============================================================================
    // 2 - the divisor
    // =============================================================================

    static void divisor() {
        // 34.4.7: 256 kernel clocks over the baud rate, from 0x300 to twenty bits.
        verdict("9600 baud from 32768 Hz is 0x36A, the nearest", lpuart_brr(32'768, 9600) == 874u);
        verdict("the clock is 3 to 4096 times the rate, and no other",
                lpuart_brr(28'800, 9600) == 0x300u && !lpuart_brr(28'000, 9600) && lpuart_brr(39'320'000, 9600).has_value() &&
                    !lpuart_brr(39'321'600, 9600) && !lpuart_brr(0, 9600) && !lpuart_brr(32'768, 0) &&
                    lpuart_min_hz(9600) == 28'800u && lpuart_max_hz(9600) == 39'321'600u);
        verdict("what a divisor gives reads back", lpuart_actual_baud(32'768, 874) == 9597u && lpuart_actual_baud(32'768, 0x2FF) == 0u);

        struct Rate {
            const char* name;
            uint32_t brr;
            UsartPrescaler prescaler;
            uint32_t eighty_bits;   ///< in cycles
        };
        constexpr Rate table[] = {
            {"LPUARTDIV 0x300, the smallest", 0x300, UsartPrescaler::div1, 240},
            {"200 cycles a bit", div(200), UsartPrescaler::div1, 16'000},
            {"874 cycles and a half", 256 * 874 + 128, UsartPrescaler::div1, 69'960},
            {"0xFFFFF, the largest", 0xF'FFFF, UsartPrescaler::div1, 327'679},
            {"400 cycles by a prescaler of 4", div(100), UsartPrescaler::div4, 32'000},
            {"5120 by one of 256", div(20), UsartPrescaler::div256, 409'600},
        };
        uint32_t judged = 0;
        for (const Rate& r : table) {
            const uint32_t cycles = r.eighty_bits / 80u + 1u;
            const bool ok = open({.brr = r.brr, .prescaler = r.prescaler});
            for (uint32_t i = 0; i < 64u && L::flag(UsartFlag::txfnf); ++i) {
                L::write_data(byte(i));
            }
            Instant second, end;
            const bool seen = ok && rise([] { return L::flag(UsartFlag::txfnf); }, second, 24u * cycles + us(50)) &&
                              rise([] { return L::flag(UsartFlag::tc); }, end, 100u * cycles + us(50));
            close();
            if (!seen) {
                say(r.name, ": this core does not fill the FIFO before the wire empties it");
                continue;
            }
            // The bits of a fractional divisor are whole cycles whose mean it is, so
            // eight frames are within a cycle a frame, and the flags within two
            // periods of the prescaled clock of their edges.
            const uint32_t edge = 2u * usart_prescaler_divisor(r.prescaler) + 12u;
            timed(r.name, lapse(second, end), r.eighty_bits - edge, r.eighty_bits + edge);
            ++judged;
        }
        Desk::bench.at_least("rates slow enough for this core", judged, 4u);
    }

    // =============================================================================
    // 3 - frames
    // =============================================================================

    /// What RDR shows for a word written: the parity in the top bit (34.4.10).
    static constexpr uint16_t received(uint16_t v, const UartFormat& f) {
        const uint32_t bits = static_cast<uint32_t>(f.bits);
        if (f.parity == UartParity::none) {
            return static_cast<uint16_t>(v & ((1u << bits) - 1u));
        }
        const uint32_t data = v & ((1u << (bits - 1u)) - 1u);
        const bool odd = (std::popcount(data) & 1) != 0;
        return static_cast<uint16_t>(data | (odd != (f.parity == UartParity::odd) ? 1u << (bits - 1u) : 0u));
    }

    static void frames() {
        uint32_t right = 0;
        for (const UartBits bits : {UartBits::eight, UartBits::nine, UartBits::seven}) {
            for (const UartParity parity : {UartParity::none, UartParity::even, UartParity::odd}) {
                for (const uint8_t stops : {uint8_t{1}, uint8_t{2}}) {
                    const UartFormat f{bits, parity, stops};
                    const bool ok = open({.format = f, .brr = div(bit), .fifo = stops == 1u});
                    uint32_t whole = 0;
                    for (const uint16_t v : {uint16_t{0}, uint16_t{0x1FF}, uint16_t{0x0A6}, uint16_t{0x131}}) {
                        whole += echo(v) == Got{received(v, f), 0u, true};
                    }
                    close();
                    right += ok && whole == 4u;
                    if (whole != 4u) {
                        say(static_cast<uint32_t>(bits), " bits, parity ", static_cast<uint32_t>(parity), ", stop ", stops, ": ", whole, " of 4");
                    }
                }
            }
        }
        Desk::bench.equals("formats whole", right, 18u);

        bool ok = open({.brr = div(bit)}, [] {
            return L::character_match(0x42) && L::fifo_thresholds(UartFifoThreshold::seven_eighths, UartFifoThreshold::none);
        });
        L::send_break();
        verdict("a break is a character of zeros with FE", ok && Tools::template get<L>(frame_limit) == Got{0, UsartFlag::fe, true});
        verdict("the frame after it is whole, and no match", echo(0x24) == Got{0x24, 0u, true} && !L::flag(UsartFlag::cmf));
        verdict("a character match", echo(0x42) == Got{0x42, 0u, true} && L::flag(UsartFlag::cmf));
        L::clear_flags(UsartClear::idle);
        (void)echo(0x5A);
        Instant idle{};
        const bool early = L::flag(UsartFlag::idle);
        verdict("the idle line is told after a frame's time of it",
                !early && rise([] { return L::flag(UsartFlag::idle); }, idle, frame_limit));
        // Nine wait, the tenth is the overrun.
        uint32_t steps = 0;
        for (uint32_t i = 0; i < 12u; ++i) {
            (void)Tools::template put<L>(byte(i), frame_limit);
            (void)sent_all();
            steps += L::flag(UsartFlag::rxft) == (i >= 6u) && L::flag(UsartFlag::ore) == (i >= 9u);
        }
        L::clear_flags(UsartClear::ore);
        uint32_t kept = 0;
        while (kept < 12u && Tools::template get<L>(us(5)) == Got{byte(kept), 0u, true}) {
            ++kept;
        }
        verdict("nine characters wait, the ones after them are the overrun's", steps == 12u && kept == 9u);
        close();
    }

    // =============================================================================
    // 4 - the transport
    // =============================================================================

    using Options = typename C::Options;

    template <Options opts, typename TxEngine = typename C::NoEngine, typename RxEngine = typename C::NoEngine>
    static void stream(const char* name) {
        using T = UsartV4Uart<L, wire, 64, 32, TxEngine, RxEngine, opts>;
        body_ = [] { (void)T::isr(); };
        dma_body_ = [] {
            if constexpr (T::has_tx_engine || T::has_rx_engine) {
                (void)T::dma_isr();
            }
        };
        const bool ok = T::init(Desk::clock, hz / streamed);
        pause(30u * streamed);
        uint8_t b = 0;
        while (T::read_byte(b)) {
        }
        T::clear_errors();
        Flow f{.total = 150, .salt = 31};
        (void)wait([&] {
            Tools::template feed<T>(f);
            Tools::template drink<T>(f);
            return f.got >= f.total;
        }, patience(f.total, streamed));
        const bool clean = Tools::template clean<T>();
        Desk::bench.verdict("150 bytes and their echo, ", name, ok && f.whole() && clean);
        if (!f.whole() || !clean) {
            say(f.sent, " sent, ", f.got, " came, ", f.wrong, " wrong");
            Tools::template tell<T>("LPUART");
        }
        (void)wait([] { return T::tx_idle(); }, patience(4, streamed));
        T::release();
        body_ = nothing;
        dma_body_ = nothing;
    }

    static void transport() {
        stream<Options{.half_duplex = true}>("through the FIFO");
        stream<Options{.fifo = false, .half_duplex = true}>("a character at a time");
        stream<Options{.kernel_clock = Desk::awake, .half_duplex = true}>("from a clock that a Stop leaves running");
        if constexpr (engines) {
            stream<Options{.half_duplex = true}, typename Desk::LowPowerTx, typename Desk::LowPowerRx>("on two DMA channels");
        } else {
            Desk::bench.skip("the desk names no DMA engines for it");
        }
        using T = UsartV4Uart<L, wire, 64, 32, typename C::NoEngine, typename C::NoEngine, Options{.half_duplex = true}>;
        verdict("a rate past a third of the clock, or under its 4096th, is no port",
                !T::init(Desk::clock, hz / 2u) && !T::init(Desk::clock, hz / 4100u));
        body_ = [] { (void)T::isr(); };
        const bool ok = T::init(Desk::clock, hz / streamed) && T::set_baud(Desk::clock, hz / 2000u) == BaudChange::done;
        verdict("set_baud() writes the divisor", ok && L::brr() == *lpuart_brr(hz, hz / 2000u) && L::enabled());
        T::release();
        body_ = nothing;
    }
};

} // namespace brio
