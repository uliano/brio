/*
 * rows.hpp
 *
 * How a chip's tables leave the compiler. Each file of chips/ asks the
 * family's own functions for every cell of their domain - every instance,
 * every signal, every pad of the ports A to K - and writes each answer down
 * as a row, in the words ST's data has for it: signal SPI1_SCK, pad PB3,
 * function number 5. The pads a package bonds are in files of their own,
 * chips/packages_*.cpp, compiled once for each package. The compiler computes
 * the rows into one constant in a section of its own; compare.py takes that
 * section out of the object file and runs nothing.
 *
 * A row's `table` is the name compare.py knows the table by. A table states
 * once, with read(), whether the family has read it for this part: an
 * unread table's rows are not written.
 */

#pragma once

#include <stdint.h>

#include <utility>

namespace tables {

/// A cell with no function number: a pad's additional function.
inline constexpr uint16_t additional = 0xFFFF;

struct [[gnu::packed]] Row {
    char table[16];
    char signal[20];
    char port;
    uint8_t pin;
    uint16_t value[3];
};
static_assert(sizeof(Row) == 44);   // compare.py's ROW

/// A signal's name: "SPI", 1, "_SCK".
struct Name {
    char text[20] = {};

    consteval Name(const char* whole) { add(whole); }
    consteval Name(const char* head, uint8_t number, const char* tail = "") {
        add(head);
        add(number);
        add(tail);
    }
    consteval Name(const char* head, uint8_t number, const char* middle, uint8_t second) {
        add(head);
        add(number);
        add(middle);
        add(second);
    }

private:
    uint8_t length = 0;

    consteval void add(const char* s) {
        while (*s != 0) {
            text[length++] = *s++;   // one too long does not compile
        }
    }
    consteval void add(uint8_t n) {
        if (n >= 10u) {
            text[length++] = static_cast<char>('0' + n / 10u);
        }
        text[length++] = static_cast<char>('0' + n % 10u);
    }
};

struct Rows {
    Row at[800] = {};
    uint16_t count = 0;

    consteval void add(const char* table, const Name& signal, char port, uint8_t pin, uint16_t a, uint16_t b = 0,
                       uint16_t c = 0) {
        Row& r = at[count++];
        for (uint8_t i = 0; table[i] != 0; ++i) {
            r.table[i] = table[i];
        }
        for (uint8_t i = 0; i < 20u; ++i) {
            r.signal[i] = signal.text[i];
        }
        r.port = port;
        r.pin = pin;
        r.value[0] = a;
        r.value[1] = b;
        r.value[2] = c;
    }

    /// Whether this part's table was read by the family.
    consteval void read(const char* table, bool yes) { add(table, "read", 0, 0, yes ? 1u : 0u); }
    consteval void pad(const char* table, const Name& signal, char port, uint8_t pin, uint16_t function) {
        add(table, signal, port, pin, function);
    }
    consteval void request(const char* table, const Name& signal, uint16_t number) { add(table, signal, 0, 0, number); }
    consteval void stream(const char* table, const Name& signal, uint8_t controller, uint8_t stream, uint8_t channel) {
        add(table, signal, 0, 0, controller, stream, channel);
    }
    consteval void fact(const char* table, const Name& what, uint16_t value) { add(table, what, 0, 0, value); }
};

/// f(port, pin) for every pad an STM32 can have.
template <typename F>
consteval void each_pad(F f) {
    for (char port = 'A'; port <= 'K'; ++port) {
        for (uint8_t pin = 0; pin < 16u; ++pin) {
            f(port, pin);
        }
    }
}

/// f.operator()<n>() for n from 1 to `last`.
template <uint8_t last, typename F>
consteval void each_instance(F f) {
    [&]<uint8_t... i>(std::integer_sequence<uint8_t, i...>) {
        (f.template operator()<static_cast<uint8_t>(i + 1u)>(), ...);
    }(std::make_integer_sequence<uint8_t, last>{});
}

/// Each port's bonded pads in the build's package (chips/packages_*.cpp).
template <typename Ports>
consteval void bonded_rows(Rows& r, bool pads_read, Ports pads_of) {
    r.read("bonded", pads_read);
    for (char port = 'A'; port <= 'K'; ++port) {
        if (pads_read && pads_of(port) != 0u) {
            r.add("bonded", "port", port, 0, pads_of(port));
        }
    }
}

/// The pads that hold a Type-C pull-down until the part is told otherwise.
template <typename Holding>
consteval void dead_battery_rows(Rows& r, Holding holding) {
    r.read("dead battery", true);
    each_pad([&](char port, uint8_t pin) {
        if ((holding(port) >> pin) & 1u) {
            r.pad("dead battery", "UCPD_CC", port, pin, additional);
        }
    });
}

} // namespace tables

/// Put a file's rows in the object, where compare.py looks for them.
#define ST_TABLES_ROWS(build) \
    extern "C" [[gnu::used, gnu::section(".st_tables")]] constexpr tables::Rows st_tables_rows = build()
