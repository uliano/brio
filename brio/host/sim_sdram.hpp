/*
 * sim_sdram.hpp
 *
 * A single-data-rate SDRAM made of RAM: the memory chip behind the model of
 * ST's memory controller (brio/host/sim_fmc_v1.hpp). It keeps the data, one
 * open row for each of its internal banks, its mode register, and the state its
 * power-up sequence has reached; and it holds the controller to its data
 * sheet: a command out of its order, a row opened too soon, a refresh that did not
 * come. The controller says what goes on the command lines and when; the memory
 * answers with data or with a breach (SimBus::breach()).
 *
 *     brio::SimSdram sdram{{.row_bits = 12, .column_bits = 8, .bank_bits = 2, .bytes = 2}};
 *     controller.fit(2, sdram);                    // on the controller's bank 2
 *
 * What a device of this kind asks is the JEDEC sequence, which the manual of
 * the controller repeats (RM0090 37.7.3): a stable clock with CKE high for
 * 100 us, every bank precharged, at least two refreshes, the mode register
 * loaded with every bank idle. The times are those of the two memories ST's boards
 * carry, the slower where they differ.
 *
 * THE CHARGE. Every row wants a refresh within `retention_ns`. The memory counts
 * the refreshes and refreshes its rows in turn; when a row's turn comes later than
 * that, or an access finds one that late, the contents are lost, all of them at
 * once, and come back altered. Real cells hold for seconds at room temperature:
 * the model holds for what the data sheet promises.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <string>
#include <vector>

#include "host/sim_bus.hpp"

namespace brio {

/// The geometry, and the times in nanoseconds.
struct SimSdramShape {
    uint8_t row_bits = 12;
    uint8_t column_bits = 8;
    uint8_t bank_bits = 2;
    uint8_t bytes = 2;             ///< of the data bus
    uint32_t power_up_ns = 100'000;
    uint32_t mode_ns = 12;         ///< tMRD, LOAD MODE to any command
    uint32_t exit_ns = 70;         ///< tXSR, out of self-refresh to ACTIVE
    uint32_t active_ns = 42;       ///< tRAS, ACTIVE to PRECHARGE; the least stay in self-refresh too
    uint32_t cycle_ns = 60;        ///< tRC, ACTIVE to ACTIVE and REFRESH to the next command
    uint32_t write_ns = 12;        ///< tWR, the last data written to PRECHARGE
    uint32_t precharge_ns = 18;    ///< tRP
    uint32_t column_ns = 18;       ///< tRCD, ACTIVE to READ or WRITE
    uint32_t retention_ns = 64'000'000;
    uint8_t refreshes = 2;         ///< asked before the mode register

    constexpr uint32_t size() const { return (uint32_t{bytes} << (row_bits + column_bits + bank_bits)); }
    constexpr uint32_t rows() const { return 1u << row_bits; }
};

class SimSdram {
public:
    explicit SimSdram(const SimSdramShape& shape = {}) : shape_(shape), data_(shape.size()), refreshed_(shape.rows()) {}
    SimSdram(const SimSdram&) = delete;
    SimSdram& operator=(const SimSdram&) = delete;

    const SimSdramShape& shape() const { return shape_; }

    /// Power applied at `hz` cycles a second of the bus's time: the contents
    /// are whatever they are.
    void power(uint32_t hz) {
        hz_ = hz;
        stage_ = Stage::dark;
        std::fill(data_.begin(), data_.end(), uint8_t{0xA5});
        row_.fill(none);
        opened_.fill(0);
        written_.fill(0);
        mode_ = 0;
        count_ = refreshes_ = 0;
        clocked_at_ = 0;
        epoch_ = 0;
        asleep_ = false;
        lost_ = 0;
        mode_known_ = false;
        ready_at_ = 0;
    }

    /// The bus's cycles in so many nanoseconds, rounded up.
    uint64_t cycles(uint32_t ns) const { return (uint64_t{ns} * hz_ + 999'999'999u) / 1'000'000'000u; }

    // ---- the command lines, each at an instant of the bus's time ------------------

    void clock_enable(uint64_t at) {
        if (stage_ == Stage::dark) {
            stage_ = Stage::clocked;
            clocked_at_ = at;
        }
    }
    /// The clock stopped under the memory, or the controller reset: it keeps its
    /// charge and its mode, and the sequence starts again.
    void clock_gone() {
        stage_ = Stage::dark;
        refreshes_ = 0;
        asleep_ = false;
        row_.fill(none);
    }

    void precharge_all(uint64_t at) {
        if (stage_ == Stage::dark) {
            breach("PRECHARGE with no clock");
            return;
        }
        if (stage_ == Stage::clocked) {
            if (at < clocked_at_ + cycles(shape_.power_up_ns)) {
                breach("PRECHARGE before the power-up delay has passed");
            }
            stage_ = Stage::idle;
        }
        for (size_t b = 0; b < row_.size(); ++b) {
            close(static_cast<uint8_t>(b), at);
        }
        settled(at, "PRECHARGE");
        after(at, shape_.precharge_ns);
    }

    void refresh(uint64_t at) {
        if (stage_ == Stage::dark || stage_ == Stage::clocked) {
            breach("REFRESH before the banks were precharged");
            return;
        }
        if (any_open()) {
            breach("REFRESH with a row open");
        }
        settled(at, "REFRESH");
        after(at, shape_.cycle_ns);
        refreshes_ = static_cast<uint8_t>(std::min<uint32_t>(refreshes_ + 1u, 255u));
        check_charge(at);   // the oldest row's turn
        refreshed_[count_ % shape_.rows()] = at;
        ++count_;
    }

    void load_mode(uint64_t at, uint16_t mode) {
        if ((stage_ != Stage::idle && stage_ != Stage::ready) || refreshes_ < shape_.refreshes) {
            breach("LOAD MODE before the precharge and the refreshes it follows");
        }
        if (any_open()) {
            breach("LOAD MODE with a row open");
        }
        settled(at, "LOAD MODE");
        after(at, shape_.mode_ns);
        mode_ = mode;
        mode_known_ = true;
        if (stage_ == Stage::idle) {
            stage_ = Stage::ready;
        }
        if ((mode & 0x7u) != 0u) {
            breach("the mode register's burst length is not 1 (RM0090 37.7.3 step 7)");
        }
    }

    void self_refresh(uint64_t at) {
        if (any_open()) {
            breach("SELF REFRESH with a row open");
        }
        settled(at, "SELF REFRESH");
        check_charge(at);
        asleep_ = true;
        slept_at_ = at;
    }
    void wake(uint64_t at) {
        if (at < slept_at_ + cycles(shape_.active_ns)) {
            breach("self-refresh left before its shortest stay");
        }
        asleep_ = false;
        epoch_ = at;
        count_ = 0;
        after(at, shape_.exit_ns);
    }
    bool asleep() const { return asleep_; }

    void activate(uint64_t at, uint8_t bank, uint32_t row) {
        if (row_[bank] != none) {
            breach("ACTIVE in a bank whose row is open");
        }
        if (at < opened_[bank] + cycles(shape_.cycle_ns) && opened_[bank] != 0u) {
            breach("a second ACTIVE in one bank within tRC");
        }
        settled(at, "ACTIVE");
        check_charge(at);
        row_[bank] = row;
        opened_[bank] = at;
        written_[bank] = 0;
    }
    void precharge(uint64_t at, uint8_t bank) {
        close(bank, at);
        after(at, shape_.precharge_ns);
    }

    /// One beat of data at a column, one byte lane a bit of `lanes`.
    uint32_t read(uint64_t at, uint8_t bank, uint32_t column, uint8_t cas) {
        column_command(at, bank);
        if (mode_known_ && ((mode_ >> 4) & 0x7u) != cas) {
            breach("the controller's CAS latency is not the mode register's");
        }
        uint32_t value = 0;
        for (uint8_t i = 0; i < 4u; ++i) {
            // A lane with no memory on it floats.
            const uint32_t lane = i < shape_.bytes ? data_[place(bank, column) + i] : 0xFFu;
            value |= lane << (8u * i);
        }
        return value;
    }
    void write(uint64_t at, uint8_t bank, uint32_t column, uint32_t value, uint8_t lanes) {
        column_command(at, bank);
        for (uint8_t i = 0; i < shape_.bytes; ++i) {
            if ((lanes & (1u << i)) != 0u) {
                data_[place(bank, column) + i] = static_cast<uint8_t>(value >> (8u * i));
            }
        }
        written_[bank] = at;
    }

    // ---- what the controller, and a test, ask ---------------------------------------

    static constexpr uint32_t none = ~uint32_t{0};
    uint32_t open_row(uint8_t bank) const { return row_[bank]; }
    bool any_open() const {
        return std::any_of(row_.begin(), row_.end(), [](uint32_t r) { return r != none; });
    }
    /// Whether the sequence has come to its end.
    bool ready() const { return stage_ == Stage::ready; }
    uint16_t mode() const { return mode_; }
    /// How many refreshes came from the controller since the last wake or power-up.
    uint64_t refreshes() const { return count_; }
    /// How many times the contents were lost.
    uint32_t lost() const { return lost_; }

private:
    enum class Stage : uint8_t { dark, clocked, idle, ready };

    static void breach(const char* what) { SimBus::breach(std::string("SDRAM: ") + what); }

    uint64_t retention() const { return cycles(shape_.retention_ns); }
    void after(uint64_t at, uint32_t ns) { ready_at_ = std::max(ready_at_, at + cycles(ns)); }
    void settled(uint64_t at, const char* command) {
        if (at < ready_at_) {
            breach((std::string(command) + " before the command ahead of it has had its time").c_str());
        }
    }

    void close(uint8_t bank, uint64_t at) {
        if (row_[bank] == none) {
            return;
        }
        if (at < opened_[bank] + cycles(shape_.active_ns)) {
            breach("a row closed within tRAS");
        }
        if (written_[bank] != 0u && at < written_[bank] + cycles(shape_.write_ns)) {
            breach("a row closed within tWR of a write");
        }
        row_[bank] = none;
    }

    void column_command(uint64_t at, uint8_t bank) {
        check_charge(at);
        if (row_[bank] == none) {
            breach("READ or WRITE in a bank with no row open");
        }
        if (at < opened_[bank] + cycles(shape_.column_ns)) {
            breach("READ or WRITE within tRCD of the row's opening");
        }
    }

    size_t place(uint8_t bank, uint32_t column) const {
        const uint32_t row = row_[bank] & (shape_.rows() - 1u);
        const uint32_t col = column & ((1u << shape_.column_bits) - 1u);
        const uint32_t bk = bank & ((1u << shape_.bank_bits) - 1u);
        return ((((size_t{bk} << shape_.row_bits) | row) << shape_.column_bits) | col) * shape_.bytes;
    }

    void check_charge(uint64_t at) {
        const uint64_t oldest = count_ < shape_.rows() ? epoch_ : refreshed_[count_ % shape_.rows()];
        if (at - oldest > retention()) {
            lose();
            epoch_ = at;
            count_ = 0;
        }
    }
    void lose() {
        ++lost_;
        for (uint8_t& b : data_) {
            b = static_cast<uint8_t>(b ^ 0x5Au);
        }
    }

    SimSdramShape shape_;
    std::vector<uint8_t> data_;
    std::vector<uint64_t> refreshed_;
    std::array<uint32_t, 4> row_{none, none, none, none};
    std::array<uint64_t, 4> opened_{}, written_{};
    uint32_t hz_ = 1;
    Stage stage_ = Stage::dark;
    uint16_t mode_ = 0;
    bool mode_known_ = false;
    uint8_t refreshes_ = 0;
    uint64_t count_ = 0, clocked_at_ = 0, epoch_ = 0, slept_at_ = 0, ready_at_ = 0;
    bool asleep_ = false;
    uint32_t lost_ = 0;
};

} // namespace brio
