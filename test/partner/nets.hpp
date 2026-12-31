// The ten nets of the harness and the partner's hold on them.
//
// The harness is the bench's one set of wires: the board under test joins two
// instances of each of its peripherals through them, and the PARTNER, an
// RP2350B fixed to the harness, has a pad on every one. Its PIO programs watch
// the nets, disturb them, or stand at the far end of a link. Each header of
// this directory is one of those roles, written over a chip type (the concept
// Chip below) so that the same code runs on the RP2350B
// (partner/rp2350_chip.hpp) and on its model on a PC (partner/sim_chip.hpp).
//
//     using R = partner::Recorder<Board, 0, 0, 0>;      // PIO0, machine 0, DMA channel 0
//     partner::Nets<Board>::open();                     // every net an input, nothing driven
//     R::arm({.trigger = partner::Edge{partner::Net::nss, false}}, memory);
//     while (!R::done()) {}
//
// ONE SHAPE FOR ALL: arm() takes the role's settings, loads its program and
// leaves it waiting. Whatever the role was doing is over first, so when the
// settings ask for what it cannot do, or another role holds what it needs,
// arm() answers false and THE ROLE IS RELEASED: nothing runs and no net is
// held. What it recorded or received is read before it is armed again. What
// happens next is started by an edge on a wire, and is told in cycles of
// clk_sys from that edge; done() says it is over; release() lets every net go
// and gives the program's room back. All of them belong to one context.
//
// A cycle here is one of clk_sys, 6.67 ns at 150 MHz. An edge reaches a
// program through the pads' synchronizer, so "k cycles after the edge" is
// always k to k + 1: the edge falls anywhere between two ticks of a clock
// that is not the other board's.
//
// A NET HAS ONE DRIVER HERE. The pad of a net is handed to one PIO block at a
// time, so arm() refuses a net another role of the partner drives. Watching
// asks for nothing: any number of roles read any net, whoever drives it.
// What the board under test drives is another matter: a role that holds a
// net against a push-pull output fights it, and wins only over a series
// resistor at that output (partner/fault.hpp).

#pragma once

#include <stdint.h>

#include <array>
#include <concepts>
#include <optional>

#include "rp2350/pio_program.hpp"

namespace partner {

/// The nets in the order of the partner's pads, so that one IN of ten pins
/// reads them all: an SPI's five wires, an I2C's two (pulled up on the
/// harness), a USART's three. `tx_rx` runs from the first instance's
/// transmitter to the second's receiver, `rx_tx` back.
enum class Net : uint8_t { sck, miso, mosi, nss, rdy, scl, sda, tx_rx, rx_tx, cts_rts };

inline constexpr uint8_t net_count = 10;
/// GP2 is the first of the ten.
inline constexpr uint8_t first_pad = 2;
/// Kept for the board under test, and touched by nothing here: its console
/// (UART0 on GP12 and GP13), its reset line, its supply on an input of the
/// converter.
inline constexpr uint8_t console_tx_pad = 12;
inline constexpr uint8_t console_rx_pad = 13;
inline constexpr uint8_t nrst_pad = 14;
inline constexpr uint8_t supply_pad = 40;

constexpr uint8_t number(Net n) { return static_cast<uint8_t>(n); }
constexpr uint8_t pad_of(Net n) { return static_cast<uint8_t>(first_pad + number(n)); }
constexpr uint16_t bit_of(Net n) { return static_cast<uint16_t>(1u << number(n)); }
constexpr const char* name_of(Net n) {
    constexpr std::array<const char*, net_count> names{"sck", "miso", "mosi", "nss",   "rdy",
                                                       "scl", "sda",  "tx_rx", "rx_tx", "cts_rts"};
    return names[number(n)];
}

struct Edge {
    Net net = Net::sck;
    bool rising = true;
};

enum class Pull : uint8_t { none, up, down };

// ---- what the chip under the roles offers ----------------------------------

/// One state machine: the verbs of brio's PioSm<n, sm> the roles use.
template <typename S>
concept Machine = requires(brio::PioProgram<1> program, brio::PioSmConfig config, uint8_t pin, uint8_t count, bool on,
                           uint32_t word, brio::PioInstr instr) {
    { S::init(program, pin, config) } -> std::same_as<bool>;
    S::enable(on);
    S::restart();
    S::pin_directions(pin, count, on);
    S::pin_levels(pin, count, on);
    S::push(word);
    { S::exec_wait(instr) } -> std::same_as<bool>;
    { S::address() } -> std::same_as<uint8_t>;
    { S::tx_empty() } -> std::same_as<bool>;
    { S::tx_stalled() } -> std::same_as<bool>;
    S::clear_fifo_debug();
};
/// One block: the verbs of brio's Pio<n>.
template <typename B>
concept Block = requires(brio::PioProgram<1> program, uint8_t at) {
    { B::add(program) } -> std::same_as<std::optional<uint8_t>>;
    B::unload(at, at);
};
/// One DMA channel moving words between memory and a machine's FIFO.
template <typename D, typename S>
concept Channel = requires(const uint32_t* from, uint32_t* to, uint32_t words) {
    D::template feed<S>(from, words);
    D::template collect<S>(to, words);
    { D::left() } -> std::same_as<uint32_t>;
    D::stop();
};
/// The whole: clk_sys, the pads by number, the three above as templates.
template <typename C>
concept Chip = requires(uint8_t gpio, uint8_t block, bool level, Pull pull) {
    { C::sys_hz } -> std::convertible_to<uint32_t>;
    C::hand(gpio, block);           // to a PIO block, no pull
    C::drive(gpio, level);          // an output of the processor's
    C::input(gpio, pull);           // read, not driven
    { C::read(gpio) } -> std::same_as<bool>;
    requires Machine<typename C::template Sm<0, 0>>;
    requires Block<typename C::template Block<0>>;
    requires Channel<typename C::template Dma<0>, typename C::template Sm<0, 0>>;
};

// ---- who drives what -------------------------------------------------------

/// The nets as the partner holds them.
template <Chip C>
struct Nets {
    Nets() = delete;

    /// Every net an input without a pull, claimed by nobody. Until it ran,
    /// an RP2350's pads have the pull-down and the isolation of power-up.
    static void open() {
        for (uint8_t i = 0; i < net_count; ++i) {
            let_go(static_cast<Net>(i));
        }
    }
    /// Take the nets of `mask` for `who` (any number but 0): all of them, or
    /// none and false when another has one.
    static bool claim(uint16_t mask, uint8_t who) {
        for (uint8_t i = 0; i < net_count; ++i) {
            if (((mask >> i) & 1u) != 0u && owner_[i] != 0u && owner_[i] != who) {
                return false;
            }
        }
        for (uint8_t i = 0; i < net_count; ++i) {
            if (((mask >> i) & 1u) != 0u) {
                owner_[i] = who;
            }
        }
        return true;
    }
    /// Give back every net of `who`, each an input again.
    static void give_back(uint8_t who) {
        for (uint8_t i = 0; i < net_count; ++i) {
            if (owner_[i] == who) {
                let_go(static_cast<Net>(i));
            }
        }
    }
    /// One net an input without a pull, and nobody's.
    static void let_go(Net n) {
        C::input(pad_of(n), Pull::none);
        owner_[number(n)] = 0;
    }
    static bool free(Net n) { return owner_[number(n)] == 0u; }
    static bool read(Net n) { return C::read(pad_of(n)); }

private:
    static inline std::array<uint8_t, net_count> owner_{};
};

/// A role's place on the chip: one machine of one block, its program while
/// it is loaded, and the nets it drives.
template <Chip C, uint8_t block, uint8_t sm>
struct Seat {
    Seat() = delete;
    using Sm = typename C::template Sm<block, sm>;
    using Pio = typename C::template Block<block>;
    static constexpr uint8_t who = static_cast<uint8_t>(1u + 4u * block + sm);

    /// The program loaded, its machine configured, and the nets of `drives`
    /// the role's; nothing runs and nothing is driven.
    template <uint8_t N>
    static bool take(const brio::PioProgram<N>& program, const brio::PioSmConfig& config, uint16_t drives = 0) {
        release();
        if (!Nets<C>::claim(drives, who)) {
            return false;
        }
        const auto at = Pio::add(program);
        if (!at) {
            Nets<C>::give_back(who);
            return false;
        }
        offset_ = *at;
        length_ = N;
        drives_ = drives;
        if (!Sm::init(program, offset_, config)) {
            release();
            return false;
        }
        // init() empties a FIFO by executing OUTs, and under autopull the last
        // of them refills the shift register with the word it was to discard
        // (data sheet 11.5.4.2). A restart counts the register as empty again.
        Sm::restart();
        return true;
    }
    /// The nets handed to the block, at the levels of `levels`; those of
    /// `outputs` driven from here on, the others when the program says so.
    /// After every load() and jump(), whose instructions carry a side-set of
    /// zero to a machine that has one.
    static void hold(uint16_t levels, uint16_t outputs) {
        for (uint8_t i = 0; i < net_count; ++i) {
            if (((drives_ >> i) & 1u) != 0u) {
                // The level and the direction stand before the pad changes
                // hands, so the net sees nothing but its new driver.
                const uint8_t pad = static_cast<uint8_t>(first_pad + i);
                Sm::pin_levels(pad, 1, ((levels >> i) & 1u) != 0u);
                Sm::pin_directions(pad, 1, ((outputs >> i) & 1u) != 0u);
                C::hand(pad, block);
            }
        }
    }
    static void start() { Sm::enable(true); }
    /// The entry, when it is not the program's first instruction.
    static void jump(uint8_t to) {
        (void)Sm::exec_wait(brio::pio_jmp(brio::PioJmp::always, static_cast<uint8_t>(offset_ + to)));
    }
    /// The machine stopped, its nets let go, its instructions free.
    static void release() {
        if (length_ == 0u) {
            return;
        }
        Sm::enable(false);
        Nets<C>::give_back(who);
        Pio::unload(offset_, length_);
        length_ = 0;
        drives_ = 0;
    }
    static bool taken() { return length_ != 0u; }
    /// Where the machine stands, in the program's own addresses.
    static uint8_t at() { return static_cast<uint8_t>(Sm::address() - offset_); }

    /// A scratch register before the start, through the FIFO.
    static void load(brio::PioOut to, uint32_t value) {
        Sm::push(value);
        (void)Sm::exec_wait(brio::pio_pull(false, true));
        (void)Sm::exec_wait(brio::pio_out(to, 32));
    }
    /// The OSR, left full.
    static void load_osr(uint32_t value) {
        Sm::push(value);
        (void)Sm::exec_wait(brio::pio_pull(false, true));
    }
    /// The first words of a fed FIFO waited for, so that a machine does not
    /// find it empty at its start; then the stall flags cleared.
    static bool primed() {
        for (uint16_t spins = 0; Sm::tx_empty(); ++spins) {
            if (spins == 10'000u) {
                return false;
            }
        }
        Sm::clear_fifo_debug();
        return true;
    }

private:
    static inline uint8_t offset_ = 0;
    static inline uint8_t length_ = 0;
    static inline uint16_t drives_ = 0;
};

// ---- what the programs share ------------------------------------------------

/// A program written instruction by instruction, whose length its settings
/// decide: what is not written stays out of the wrap.
template <uint8_t N>
struct Listing {
    brio::PioProgram<N> program{};
    uint8_t length = 0;

    constexpr uint8_t here() const { return length; }
    /// Returns the instruction's address.
    constexpr uint8_t add(brio::PioInstr instr) {
        program.code[length] = instr;
        return length++;
    }
    constexpr uint8_t add(brio::PioInstr instr, uint8_t side, uint8_t delay = 0) {
        return add(brio::pio_side_delay(instr, program.side, side, delay));
    }
    /// The last instruction written is the wrap's top.
    constexpr void wrap_to(uint8_t bottom) {
        program.wrap_bottom = bottom;
        program.wrap_top = static_cast<uint8_t>(length - 1u);
    }
};

constexpr brio::PioInstr wait_for(Net net, bool level) {
    return brio::pio_wait(level, brio::PioWaitOn::gpio, pad_of(net));
}

/// A length of time as `cycles` of a machine under a divider: 1 to 32
/// cycles, as many as fit with the divider at one or more, so that what the
/// divider rounds is the smallest it can be. Each period is right to 1/256 of
/// a cycle of clk_sys in the mean and to one whole cycle edge by edge.
struct Pace {
    uint8_t cycles = 1;
    brio::PioClockDiv divider{};
};
/// The pace of a length given in 1/256 of a clk_sys cycle, at most `most`
/// machine cycles; nothing under `least` cycles or past the divider.
constexpr std::optional<Pace> pace_of(uint64_t x256, uint8_t least = 1, uint8_t most = 32) {
    if (x256 < static_cast<uint64_t>(least) * 256u) {
        return {};
    }
    const uint64_t whole = x256 / 256u;
    const uint8_t cycles = static_cast<uint8_t>(whole > most ? most : whole);
    const uint64_t each = (x256 + cycles / 2u) / cycles;
    if (each > 65536u * 256u) {
        return {};
    }
    const uint32_t integer = static_cast<uint32_t>(each / 256u);
    return Pace{cycles, {static_cast<uint16_t>(integer == 65536u ? 0u : integer), static_cast<uint8_t>(each % 256u)}};
}

/// How many cycles of clk_sys, in 1/256, `count` periods of a rate last, the
/// rate off by `off_ppm` parts per million.
constexpr uint64_t cycles_x256(uint32_t sys_hz, uint32_t hz, int32_t off_ppm, uint32_t halves = 2) {
    const uint64_t rate = static_cast<uint64_t>(hz) * static_cast<uint64_t>(1'000'000 + off_ppm) / 1000u;   // in 1/1000 Hz
    return rate == 0u ? 0u : (static_cast<uint64_t>(sys_hz) * 128u * halves * 1000u + rate / 2u) / rate;
}

static_assert(pace_of(256)->cycles == 1 && pace_of(256)->divider == brio::PioClockDiv{1, 0});
static_assert(pace_of(33 * 256)->cycles == 32 && pace_of(33 * 256)->divider == brio::PioClockDiv{1, 8});
static_assert(!pace_of(255) && !pace_of(3 * 256, 4));
static_assert(cycles_x256(150'000'000, 1'000'000, 0) == 150u * 256u);
static_assert(cycles_x256(150'000'000, 1'000'000, 0, 1) == 75u * 256u);

} // namespace partner
