/*
 * usb_v4_host.hpp
 *
 * How the suite of ST's USB device block, version 4 (usb_v4_suite.hpp),
 * orders its host about. A letter that needs the other end of the cable
 * gives ORDERS - send these bytes, read those, halt that endpoint - and
 * waits for the ANSWER, a status and a number. On a PC the host is the
 * simulated one (test/test_st_usb_v4/main.cpp); on a board it is a computer
 * running test/st/usb_v4_host.py, which holds the board's console and the
 * device's USB side at once. The two sides share no bytes but the ones that
 * cross the USB: a run of data is named by a seed, and each side makes it
 * for itself (UsbPattern).
 *
 * On the console an order is a line of its own and so is its answer:
 *
 *     host> out 1 4096 17 0
 *     = 0 4096
 */

#pragma once

#include <stdint.h>

#include <array>
#include <optional>
#include <string_view>

#include "util/print.hpp"

namespace brio {

/// The bytes of a run: from one word to the next about half the bits move,
/// so a packet lost, repeated or in another's place reads wrong.
struct UsbPattern {
    static constexpr uint8_t byte(uint32_t seed, uint32_t i) {
        uint32_t x = ((seed << 20) + (i >> 2) + 1u) * 0x9E37'79B9UL;
        x ^= x >> 15;
        x *= 0x85EB'CA6BUL;
        x ^= x >> 13;
        return static_cast<uint8_t>(x >> (8u * (i & 3u)));
    }
};

/// What a host can be asked. The numbers a to d are each order's own.
enum class UsbOrder : uint8_t {
    hello,       ///< is a host there at all
    open,        ///< find the device on the bus and take its interface
    out,         ///< a bytes: endpoint a, b bytes of seed c; d = 1 closes whole packets with an empty one
    in,          ///< endpoint a, b bytes of seed c expected; d more bytes of room than that
    echo,        ///< endpoint a & 15 out, a >> 4 in: b bytes of seed c in transfers of d, each compared
    read,        ///< a vendor's control read: a bytes asked, b expected, seed c
    write,       ///< a vendor's control write: a bytes of seed c
    refuse,      ///< a request the device must stall
    halt,        ///< SET_FEATURE(ENDPOINT_HALT) on address a
    clear,       ///< CLEAR_FEATURE(ENDPOINT_HALT) on address a, and the host's own toggle
    configure,   ///< SET_CONFIGURATION(a)
    reset,       ///< a bus reset, and the enumeration after it
    suspend,     ///< the bus idle; after a milliseconds the host resumes it, with a = 0 only the device can
};
inline constexpr std::array<std::string_view, 13> usb_order_names{
    "hello", "open", "out", "in", "echo", "read", "write", "refuse", "halt", "clear", "configure", "reset", "suspend"};

/// How an order went, and its number: the bytes that crossed, mostly.
struct UsbAnswer {
    enum class Status : uint8_t {
        ok,
        stalled,     ///< the device answered with a STALL
        failed,      ///< the transfer ended in an error or a time-out
        wrong,       ///< the bytes are not the seed's; the number is the first that differs
        cannot,      ///< this host has no way to do it
        silent,      ///< no answer came
    };
    Status status = Status::silent;
    uint32_t value = 0;

    constexpr bool ok() const { return status == Status::ok; }
};

/// A computer's script at the other end of the console.
template <typename Console>
struct UsbHostOnConsole {
    static void order(UsbOrder what, uint32_t a = 0, uint32_t b = 0, uint32_t c = 0, uint32_t d = 0) {
        drain();
        at_ = Part::before;
        print(Console{}, "host> ", usb_order_names[static_cast<uint8_t>(what)].data(), " ", a, " ", b, " ", c, " ", d,
              crlf);
    }
    /// The answer, once its line is whole: "= <status> <value>".
    static std::optional<UsbAnswer> answer() {
        uint8_t c = 0;
        while (Console::read_byte(c)) {
            if (c == '=') {
                at_ = Part::status;
                number_ = 0;
            } else if (at_ == Part::before) {
                continue;
            } else if (c >= '0' && c <= '9') {
                number_ = number_ * 10u + (c - uint32_t{'0'});
                digits_ = true;
            } else if (digits_) {
                digits_ = false;
                if (at_ == Part::status) {
                    status_ = number_ <= static_cast<uint32_t>(UsbAnswer::Status::silent)
                                  ? static_cast<UsbAnswer::Status>(number_)
                                  : UsbAnswer::Status::failed;
                    at_ = Part::value;
                    number_ = 0;
                } else {
                    at_ = Part::before;
                    return UsbAnswer{status_, number_};
                }
            }
        }
        return std::nullopt;
    }

private:
    enum class Part : uint8_t { before, status, value };
    static void drain() {
        uint8_t c = 0;
        while (Console::read_byte(c)) {
        }
        digits_ = false;
    }
    static inline Part at_ = Part::before;
    static inline bool digits_ = false;
    static inline uint32_t number_ = 0;
    static inline UsbAnswer::Status status_ = UsbAnswer::Status::silent;
};

} // namespace brio
