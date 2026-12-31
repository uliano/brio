/*
 * i2c_hand.hpp
 *
 * The third party every test of an I2C bus needs, for the suites of the
 * blocks (i2c_v1_suite.hpp, i2c_v2_suite.hpp): two pads used as open-drain
 * outputs, which clock a frame, answer one, hold a line or break a byte at a
 * pace of their own. The bus has no lower bound on its rate, so a hand is as
 * slow as the core that moves it and proves the same.
 *
 * `Tools` is the suite's SuiteTools (its waits and its clock), `C` the chip's
 * table of the block (its Pad), `pins` the block's own pin description, of
 * which scl, sda and the slew class are used, and `pull` the pads' pull.
 */

#pragma once

#include <stdint.h>

#include <optional>

namespace brio {

/// The clocks after which a target transmitter left in bit `clocked` (1 to 8,
/// its first a 1) of the byte `v`, a bit where it holds SDA low, lets SDA go:
/// up to the next one the byte has, or up to the ninth, the acknowledge, which
/// is not its own to give.
constexpr uint8_t i2c_clocks_to_free(uint8_t v, uint8_t clocked) {
    uint8_t clocks = 1;
    while (clocked + clocks <= 8u && ((v >> (8u - clocked - clocks)) & 1u) == 0u) {
        ++clocks;
    }
    return clocks;
}
static_assert(i2c_clocks_to_free(0x00, 1) == 8u && i2c_clocks_to_free(0x00, 8) == 1u);
static_assert(i2c_clocks_to_free(0x05, 1) == 5u && i2c_clocks_to_free(0x05, 7) == 1u);

/**
 * Two pads as a party of the bus. `half` is half a bit. A controller's
 * frame waits for SCL to rise, as every controller must; `stuck` tells
 * that it did not within a hundred bits.
 */
template <typename Tools, typename C, auto pins, typename C::PinPull pull>
struct I2cHand {
    using Clock = typename C::template Pad<pins.scl>;
    using Data = typename C::template Pad<pins.sda>;
    static constexpr uint32_t half = Tools::us(5);
    /// Longer than anything on this bus takes: 255 bytes at 100 kHz are 23 ms.
    static constexpr uint32_t for_ever = Tools::us(400'000);
    static inline bool stuck = false;

    static void take() {
        Clock::output(true, {.pull = pull, .open_drain = true, .speed = pins.speed});
        Data::output(true, {.pull = pull, .open_drain = true, .speed = pins.speed});
        stuck = false;
        Tools::settle();
    }
    static void let_go() {
        Clock::release();
        Data::release();
    }
    static void scl(bool high) { high ? Clock::set() : Clock::clear(); }
    static void sda(bool high) { high ? Data::set() : Data::clear(); }
    /// SCL's pad push-pull, or open drain again: for a pulse whose rising
    /// edge is the pad's and not the pull-up's, where nobody else holds SCL.
    static void strong_clock(bool on) {
        Clock::output(true, {.pull = pull, .open_drain = !on, .speed = pins.speed});
    }
    static bool clock_high() { return Clock::read(); }
    static bool data_high() { return Data::read(); }
    static bool free() { return clock_high() && data_high(); }

    static void raise() {
        scl(true);
        if (!Tools::wait([] { return clock_high(); }, 200u * half)) {
            stuck = true;
        }
    }
    /// Also a repeated one, from SCL low.
    static void start() {
        sda(true);
        Tools::pause(half);
        raise();
        Tools::pause(half);
        sda(false);
        Tools::pause(half);
        scl(false);
        Tools::pause(half);
    }
    static void stop() {
        sda(false);
        Tools::pause(half);
        raise();
        Tools::pause(half);
        sda(true);
        Tools::pause(half);
    }
    static bool bit(bool out) {
        sda(out);
        Tools::pause(half);
        raise();
        Tools::pause(half);
        const bool in = data_high();
        scl(false);
        Tools::pause(half);
        return in;
    }
    /// A byte sent: whether it was acknowledged.
    static bool send(uint8_t v) {
        for (uint8_t i = 0; i < 8u; ++i) {
            (void)bit((v & (0x80u >> i)) != 0u);
        }
        return !bit(true);
    }
    static uint8_t receive(bool ack) {
        uint8_t v = 0;
        for (uint8_t i = 0; i < 8u; ++i) {
            v = static_cast<uint8_t>((v << 1) | (bit(true) ? 1u : 0u));
        }
        (void)bit(!ack);
        return v;
    }
    static bool address(uint8_t seven, bool read) {
        return send(static_cast<uint8_t>((seven << 1) | (read ? 1u : 0u)));
    }
    /// An address alone.
    static bool probe(uint8_t seven) {
        start();
        const bool there = address(seven, false);
        stop();
        return there;
    }

    // As a target of a host at the slowest clock: SCL seen to fall.
    static bool falls() {
        return Tools::wait([] { return clock_high(); }, for_ever) && Tools::wait([] { return !clock_high(); }, for_ever);
    }
    /// The host's START seen, and its byte taken and acknowledged: the byte.
    static std::optional<uint8_t> hear(bool ack) {
        uint8_t v = 0;
        for (uint8_t i = 0; i < 8u; ++i) {
            if (!Tools::wait([] { return clock_high(); }, for_ever)) {
                return {};
            }
            v = static_cast<uint8_t>((v << 1) | (data_high() ? 1u : 0u));
            if (!Tools::wait([] { return !clock_high(); }, for_ever)) {
                return {};
            }
        }
        sda(!ack);
        const bool over = falls();
        sda(true);
        return over ? std::optional<uint8_t>{v} : std::nullopt;
    }
    /// A byte given to a host that reads, from SCL low: whether the host
    /// asks for another.
    static std::optional<bool> serve(uint8_t v) {
        for (uint8_t i = 0; i < 8u; ++i) {
            sda((v & (0x80u >> i)) != 0u);
            if (!falls()) {
                return {};
            }
        }
        sda(true);
        if (!Tools::wait([] { return clock_high(); }, for_ever)) {
            return {};
        }
        const bool more = !data_high();
        return Tools::wait([] { return !clock_high(); }, for_ever) ? std::optional<bool>{more} : std::nullopt;
    }
    static bool sees_start() {
        return Tools::wait([] { return !data_high(); }, for_ever) && Tools::wait([] { return !clock_high(); }, for_ever);
    }
};

} // namespace brio
