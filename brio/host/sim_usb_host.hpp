/*
 * sim_usb_host.hpp
 *
 * The host at the other end of a simulated full-speed device's cable: the bus
 * reset, the start-of-frame packets, the enumeration, control, bulk,
 * interrupt and isochronous transfers, suspend and resume, and the faults of
 * a bad wire. It is written from the USB 2.0 specification and knows no
 * device block: SimUsbHostOf<Block> asks of the model of one what SimUsbBlock
 * lists, and the model asks nothing of the host but to be told that D+ moved
 * (`moved`, called with `self`).
 *
 *     using SimUsbHost = brio::SimUsbHostOf<SimUsbV4>;       // brio/host/sim_usb_v4.hpp
 *     static SimUsbHost host{model};
 *     host.power_on(hz); SimBus::attach(host);
 *     host.out(1, bytes, [](SimUsbTransfer& t) { ... });
 *
 * TIME. A bit is twelve millionths of a second's part: the clock's rate over
 * 12 MHz, in cycles. The wire is modelled by packets: a token of 35 bits
 * (SYNC, PID, address, endpoint, CRC5, end of packet), a data packet of 35
 * bits and eight a byte, a handshake of 19, the turn-around of the bus 7, the
 * gap a host leaves 2. No bit is stuffed, so everything comes as early as it
 * can.
 *
 * The host reports as a breach what no device may send it. It does no high
 * speed, no LPM and no hub.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <concepts>
#include <deque>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "host/sim_bus.hpp"
#include "util/usb/device.hpp"

namespace brio {

/// The packets' lengths and the gaps between them, in bit times (USB 2.0
/// 7.1.18, 8.4).
struct SimUsbTime {
    static constexpr uint32_t token = 35;
    static constexpr uint32_t known = 27;        ///< into a token, the endpoint's number is in
    static constexpr uint32_t data = 35;         ///< and eight a byte
    static constexpr uint32_t handshake = 19;
    static constexpr uint32_t turn = 7;          ///< between two packets of different senders
    static constexpr uint32_t gap = 2;           ///< between two packets of the host
    static constexpr uint32_t timeout = 18;      ///< no answer after this long
    static constexpr uint32_t frame = 12'000;
};

enum class SimUsbPid : uint8_t { out, in, setup };
enum class SimUsbAnswer : uint8_t { none, ack, nak, stall, data };

/// The packet a device answers an IN with.
struct SimUsbPacket {
    bool data1 = false;
    std::vector<uint8_t> bytes{};
};

/// The model of a device block as its host sees it: the two lines, the bus's
/// states, and a transaction in its steps - the token, the data, the end.
template <typename B>
concept SimUsbBlock = requires(B b, const std::vector<uint8_t>& bytes) {
    b.self = static_cast<void*>(nullptr);
    b.moved = static_cast<void (*)(void*)>(nullptr);
    { b.pulled_up() } -> std::same_as<bool>;
    { b.drives_k() } -> std::same_as<bool>;
    b.reset_begins();
    b.reset_seen();
    b.reset_ends();
    b.resume_begins();
    b.resume_ends();
    b.sof(uint16_t{0});
    { b.token(SimUsbPid::in, uint8_t{0}, uint8_t{0}) } -> std::same_as<SimUsbAnswer>;
    { b.in_overrun() } -> std::same_as<bool>;
    { b.in_data() } -> std::same_as<SimUsbPacket>;
    b.in_ends(true);
    { b.out_data(true, bytes, true) } -> std::same_as<SimUsbAnswer>;
    b.out_ends();
};

/// How a transfer ended. `gone`: the device left the bus, or was reset.
enum class SimUsbEnd : uint8_t { pending, done, stalled, failed, gone, dropped };

/// What the wire does to a packet.
enum class SimUsbFault : uint8_t {
    out_crc,       ///< the host's data arrives with a wrong CRC
    in_crc,        ///< the device's data arrives with a wrong CRC
    lost_ack,      ///< the host's ACK never reaches the device
    lost_answer,   ///< the device's handshake never reaches the host
};

/// One transfer of the host's, control or not.
struct SimUsbTransfer {
    using Done = std::function<void(SimUsbTransfer&)>;

    bool control = false;
    UsbSetup setup{};
    std::vector<uint8_t> out{};   ///< to send: a bulk OUT's bytes, a control write's data stage
    std::vector<uint8_t> in{};    ///< received
    size_t want = 0;              ///< most bytes to receive
    bool zero_ends = false;       ///< an OUT of whole packets closed by an empty one
    Done done{};
    SimUsbEnd end = SimUsbEnd::pending;

    // the host's own
    enum class Stage : uint8_t { setup, data, status } stage = Stage::setup;
    size_t sent = 0;
    bool zero_sent = false;
    bool dropped = false;
    uint8_t errors = 0;
};

/// What crossed an endpoint's pipe since it was opened.
struct SimUsbCounts {
    uint32_t packets = 0;    ///< carried and acknowledged
    uint32_t bytes = 0;
    uint32_t naks = 0;
    uint32_t stalls = 0;
    uint32_t silences = 0;   ///< no answer, or one not understood
    uint32_t repeats = 0;    ///< an IN packet the host had already had
};

template <SimUsbBlock Block>
class SimUsbHostOf {
public:
    explicit SimUsbHostOf(Block& usb) : usb_(&usb) {}
    SimUsbHostOf(const SimUsbHostOf&) = delete;
    SimUsbHostOf& operator=(const SimUsbHostOf&) = delete;

    enum class State : uint8_t { detached, debouncing, resetting, recovering, enumerating, configured, suspended, resuming };

    /// What a test may set before the device appears: whether the host
    /// enumerates by itself, and how long it holds the bus reset.
    bool enumerates = true;
    uint32_t reset_ms = 10;
    uint32_t debounce_ms = 100;
    /// Every setup packet sent with three bytes instead of eight, which no
    /// host does.
    bool short_setup = false;

    void power_on(uint32_t hz) {
        ms_ = hz / 1000u;
        bit_ = hz / 12'000'000u;
        enumerates = true;
        reset_ms = 10;
        debounce_ms = 100;
        short_setup = false;
        state_ = State::detached;
        phase_ = Phase::quiet;
        at_ = SimBus::never;
        sof_at_ = SimBus::never;
        frame_ = 0x7F0;   // the 11 bits wrap within the first frames
        faults_.clear();
        hold_ = 0;
        resets_ = 0;
        enumerations_ = 0;
        forget_device();
        usb_->self = this;
        usb_->moved = [](void* me) { static_cast<SimUsbHostOf*>(me)->line_moved(); };
    }

    // ---- what a test reads ----------------------------------------------------

    State state() const { return state_; }
    bool configured() const { return state_ == State::configured; }
    uint8_t address() const { return address_; }
    uint16_t frame() const { return frame_; }
    uint32_t resets() const { return resets_; }
    uint32_t enumerations() const { return enumerations_; }
    const std::vector<uint8_t>& device_descriptor() const { return device_; }
    const std::vector<uint8_t>& configuration() const { return configuration_; }
    const std::string& product() const { return product_; }
    const SimUsbCounts& counts(uint8_t endpoint_address) { return pipe(endpoint_address).counts; }
    /// What crossed every pipe, together.
    SimUsbCounts counts() const {
        SimUsbCounts all;
        for (const Pipe& p : pipes_) {
            all.packets += p.counts.packets;
            all.bytes += p.counts.bytes;
            all.naks += p.counts.naks;
            all.stalls += p.counts.stalls;
            all.silences += p.counts.silences;
            all.repeats += p.counts.repeats;
        }
        return all;
    }
    /// Transfers not ended.
    size_t waiting() const {
        size_t n = 0;
        for (const Pipe& p : pipes_) {
            n += p.queue.size();
        }
        return n;
    }

    // ---- what a test orders ---------------------------------------------------

    void control(const UsbSetup& setup, std::vector<uint8_t> out, SimUsbTransfer::Done done) {
        SimUsbTransfer t;
        t.control = true;
        t.setup = setup;
        t.want = setup.length;
        t.out = std::move(out);
        t.done = std::move(done);
        submit(0, std::move(t));
    }
    /// Bytes to an OUT endpoint, in packets of its largest size.
    void out(uint8_t number, std::vector<uint8_t> bytes, SimUsbTransfer::Done done, bool zero_ends = false) {
        SimUsbTransfer t;
        t.out = std::move(bytes);
        t.done = std::move(done);
        t.zero_ends = zero_ends;
        submit(number, std::move(t));
    }
    /// Up to `want` bytes from an IN endpoint; a short packet ends it.
    void in(uint8_t number, size_t want, SimUsbTransfer::Done done) {
        SimUsbTransfer t;
        t.want = want;
        t.done = std::move(done);
        submit(static_cast<uint8_t>(number | 0x80u), std::move(t));
    }
    /// CLEAR_FEATURE(ENDPOINT_HALT) and the host's own toggle with it.
    void clear_halt(uint8_t endpoint_address, SimUsbTransfer::Done done) {
        control({.request_type = 0x02, .request = UsbRequest::clear_feature, .value = 0, .index = endpoint_address, .length = 0},
                {}, [this, endpoint_address, done = std::move(done)](SimUsbTransfer& t) {
                    if (t.end == SimUsbEnd::done) {
                        pipe(endpoint_address).data1 = false;
                    }
                    if (done) {
                        done(t);
                    }
                });
    }
    /// SET_CONFIGURATION by hand: every pipe back at DATA0.
    void configure(uint8_t value, SimUsbTransfer::Done done) {
        control({.request_type = 0x00, .request = UsbRequest::set_configuration, .value = value, .index = 0, .length = 0},
                {}, [this, done = std::move(done)](SimUsbTransfer& t) {
                    if (t.end == SimUsbEnd::done) {
                        for (Pipe& p : pipes_) {
                            p.data1 = false;
                        }
                    }
                    if (done) {
                        done(t);
                    }
                });
    }
    /// A bus reset, then whatever `enumerates` says.
    void reset_bus() {
        if (state_ != State::detached) {
            start_reset();
        }
    }
    /// No more traffic once the packet under way has gone.
    void suspend() { suspend_asked_ = true; }
    void resume() {
        if (state_ == State::suspended) {
            begin_resume(SimBus::now());
        }
    }
    /// The control transfer under way dropped where it stands, at the next
    /// moment the wire is free; the next one's setup packet follows `delay`
    /// cycles later than it would.
    void drop_control(uint32_t delay = 0) {
        if (!pipes_[0].queue.empty()) {
            pipes_[0].queue.front().dropped = true;
        }
        hold_ = delay;
    }
    /// An endpoint's transfers dropped where they stand, at the next moment
    /// the wire is free: what a computer does before it configures a device
    /// anew.
    void cancel(uint8_t endpoint_address) { pipe(endpoint_address).cancelled = true; }
    /// The next `count` packets of an endpoint suffer `fault`, after `after`
    /// of them have gone by.
    void fault(uint8_t endpoint_address, SimUsbFault what, unsigned count = 1, unsigned after = 0) {
        faults_.push_back({endpoint_address, what, count, after});
    }

    // ---- the bus's side -------------------------------------------------------

    uint32_t read(uint32_t, uint8_t) { return 0; }
    void write(uint32_t, uint32_t, uint8_t) {}
    uint64_t next() const { return at_; }
    void run() {
        const uint64_t now = SimBus::now();
        at_ = SimBus::never;
        switch (phase_) {
            case Phase::quiet:
                break;
            case Phase::attached:
                start_reset();
                break;
            case Phase::reset_seen:
                usb_->reset_seen();
                step(Phase::reset_end, now + uint64_t{reset_ms} * ms_);
                break;
            case Phase::reset_end:
                usb_->reset_ends();
                state_ = State::recovering;
                recovered_at_ = now + 10u * ms_;
                sof_at_ = now + ms_ / 2u;
                step(Phase::free, sof_at_);
                break;
            case Phase::free:
                choose();
                break;
            case Phase::sof:
                usb_->sof(frame_);
                step(Phase::free, now + gap());
                break;
            case Phase::token_known:
                answer_ = usb_->token(pid_, target_, static_cast<uint8_t>(current_->number & 0x0Fu));
                step(Phase::token_end, now + (SimUsbTime::token - SimUsbTime::known) * bit_);
                break;
            case Phase::token_end:
                token_end(now);
                break;
            case Phase::data_end:
                data_end(now);
                break;
            case Phase::handshake_end:
                handshake_end(now);
                break;
            case Phase::resume_end:
                usb_->resume_ends();
                state_ = resumed_;
                sof_at_ = now + gap();
                recovered_at_ = now + 10u * ms_;
                step(Phase::free, sof_at_);
                break;
            case Phase::wake_seen:
                begin_resume(now);
                break;
        }
    }

private:
    enum class Phase : uint8_t {
        quiet, attached, reset_seen, reset_end, free, sof, token_known, token_end, data_end, handshake_end,
        wake_seen, resume_end,
    };
    struct Pipe {
        uint8_t number = 0;   ///< the endpoint's address
        uint8_t type = 0xFF;  ///< the descriptor's transfer type; 0xFF, no such endpoint
        uint16_t most = 64;   ///< the largest packet
        bool data1 = false;
        uint16_t served = 0xFFFF;   ///< the last frame a periodic pipe was asked in
        bool cancelled = false;
        std::deque<SimUsbTransfer> queue{};
        SimUsbCounts counts{};
    };
    struct Fault {
        uint8_t endpoint;
        SimUsbFault what;
        unsigned count;
        unsigned after;
    };

    uint32_t gap() const { return SimUsbTime::gap * bit_; }
    void step(Phase phase, uint64_t at) {
        phase_ = phase;
        at_ = at;
    }
    static size_t slot(uint8_t endpoint_address) { return (endpoint_address & 0x0Fu) + ((endpoint_address & 0x80u) != 0u ? 16u : 0u); }
    Pipe& pipe(uint8_t endpoint_address) { return pipes_[slot(endpoint_address)]; }

    void submit(uint8_t endpoint_address, SimUsbTransfer t) {
        Pipe& p = pipe(endpoint_address);
        if (state_ == State::detached || state_ == State::debouncing || p.type == 0xFFu) {
            t.end = SimUsbEnd::gone;
            if (t.done) {
                t.done(t);
            }
            return;
        }
        p.queue.push_back(std::move(t));
        if (phase_ == Phase::free) {
            at_ = std::min(at_, SimBus::now() + gap());
        }
    }

    /// Every transfer ended with `how`. The ends are told when the pipes are
    /// already empty, so that one may order anew.
    void end_all(SimUsbEnd how) {
        std::vector<SimUsbTransfer> ended;
        for (Pipe& p : pipes_) {
            for (SimUsbTransfer& t : p.queue) {
                ended.push_back(std::move(t));
            }
            p.queue.clear();
        }
        current_ = nullptr;
        for (SimUsbTransfer& t : ended) {
            t.end = how;
            if (t.done) {
                t.done(t);
            }
        }
    }
    void forget_device() {
        end_all(SimUsbEnd::gone);
        for (size_t i = 0; i < pipes_.size(); ++i) {
            pipes_[i] = Pipe{};
            pipes_[i].number = static_cast<uint8_t>((i & 0x0Fu) | (i >= 16u ? 0x80u : 0u));
        }
        pipes_[0].type = 0;
        address_ = 0;
        suspend_asked_ = false;
    }

    void line_moved() {
        const bool up = usb_->pulled_up();
        const uint64_t now = SimBus::now();
        if (state_ == State::detached) {
            if (up) {
                state_ = State::debouncing;
                failures_ = 0;
                step(Phase::attached, now + uint64_t{debounce_ms} * ms_);
            }
        } else if (!up) {
            state_ = State::detached;
            step(Phase::quiet, SimBus::never);
            sof_at_ = SimBus::never;
            forget_device();
        } else if (state_ == State::suspended && usb_->drives_k()) {
            step(Phase::wake_seen, now + ms_ / 2u);
        }
    }

    void start_reset() {
        const uint64_t now = SimBus::now();
        ++resets_;
        forget_device();
        state_ = State::resetting;
        sof_at_ = SimBus::never;
        usb_->reset_begins();
        step(Phase::reset_seen, now + 60u * bit_ / 4u);
    }
    void begin_resume(uint64_t now) {
        state_ = State::resuming;
        usb_->resume_begins();
        step(Phase::resume_end, now + 20u * ms_);
    }

    // ---- what goes on the wire next -------------------------------------------

    void choose() {
        const uint64_t now = SimBus::now();
        if (state_ == State::recovering && now >= recovered_at_) {
            state_ = State::enumerating;
            if (enumerates) {
                enumerate();
            }
        }
        if (now >= sof_at_) {
            frame_ = static_cast<uint16_t>((frame_ + 1u) & 0x7FFu);
            sof_at_ += ms_;
            step(Phase::sof, now + SimUsbTime::token * bit_);
            return;
        }
        if (suspend_asked_ && (state_ == State::configured || state_ == State::enumerating)) {
            suspend_asked_ = false;
            resumed_ = state_;
            state_ = State::suspended;
            sof_at_ = SimBus::never;
            step(Phase::quiet, SimBus::never);
            return;
        }
        for (Pipe& p : pipes_) {
            if (std::exchange(p.cancelled, false)) {
                while (!p.queue.empty()) {
                    finish(p, SimUsbEnd::dropped);
                }
            }
        }
        if (!pipes_[0].queue.empty() && pipes_[0].queue.front().dropped) {
            finish(pipes_[0], SimUsbEnd::dropped);
            if (phase_ != Phase::free) {
                return;   // what was told of the end has ordered a reset
            }
        }
        if (hold_ != 0u) {
            step(Phase::free, now + std::exchange(hold_, 0u));
            return;
        }
        if (now < recovered_at_) {
            step(Phase::free, std::min(sof_at_, recovered_at_));
            return;
        }
        // The longest transaction must end before the next frame begins.
        constexpr uint32_t longest = SimUsbTime::token + SimUsbTime::data + 8u * 64u + SimUsbTime::handshake + 40u;
        Pipe* const p = now + uint64_t{longest} * bit_ < sof_at_ ? next_pipe() : nullptr;
        if (p == nullptr) {
            step(Phase::free, sof_at_);
            return;
        }
        current_ = p;
        SimUsbTransfer& t = p->queue.front();
        target_ = address_;
        pid_ = pid(*p, t);
        step(Phase::token_known, now + SimUsbTime::known * bit_);
    }

    /// The periodic pipes once a frame, then the others in turn.
    Pipe* next_pipe() {
        for (Pipe& p : pipes_) {
            if (!p.queue.empty() && periodic(p) && p.served != frame_) {
                p.served = frame_;
                return &p;
            }
        }
        for (size_t i = 0; i < pipes_.size(); ++i) {
            turn_ = (turn_ + 1u) % pipes_.size();
            Pipe& p = pipes_[turn_];
            if (!p.queue.empty() && !periodic(p)) {
                return &p;
            }
        }
        return nullptr;
    }
    static bool periodic(const Pipe& p) { return p.type == 1u || p.type == 3u; }

    static bool reads(const SimUsbTransfer& t) { return t.setup.device_to_host(); }
    static SimUsbPid pid(const Pipe& p, const SimUsbTransfer& t) {
        if (!t.control) {
            return (p.number & 0x80u) != 0u ? SimUsbPid::in : SimUsbPid::out;
        }
        switch (t.stage) {
            case SimUsbTransfer::Stage::setup: return SimUsbPid::setup;
            case SimUsbTransfer::Stage::data: return reads(t) ? SimUsbPid::in : SimUsbPid::out;
            default: return reads(t) && t.setup.length != 0u ? SimUsbPid::out : SimUsbPid::in;
        }
    }

    /// The packet the host sends now.
    std::vector<uint8_t> packet() const {
        const SimUsbTransfer& t = current_->queue.front();
        if (t.control && t.stage == SimUsbTransfer::Stage::setup) {
            const UsbSetup& s = t.setup;
            if (short_setup) {
                return {s.request_type, s.request, 0};
            }
            return {s.request_type, s.request, static_cast<uint8_t>(s.value), static_cast<uint8_t>(s.value >> 8),
                    static_cast<uint8_t>(s.index), static_cast<uint8_t>(s.index >> 8), static_cast<uint8_t>(s.length),
                    static_cast<uint8_t>(s.length >> 8)};
        }
        if (t.control && t.stage == SimUsbTransfer::Stage::status) {
            return {};
        }
        const size_t n = std::min<size_t>(current_->most, t.out.size() - t.sent);
        const auto from = t.out.begin() + static_cast<ptrdiff_t>(t.sent);
        return {from, from + static_cast<ptrdiff_t>(n)};
    }

    void token_end(uint64_t now) {
        if (pid_ != SimUsbPid::in) {
            sending_ = packet();
            step(Phase::data_end, now + gap() + (SimUsbTime::data + 8u * sending_.size()) * bit_);
            return;
        }
        if (answer_ == SimUsbAnswer::data && usb_->in_overrun()) {
            answer_ = SimUsbAnswer::none;
        }
        if (answer_ == SimUsbAnswer::none) {
            step(Phase::handshake_end, now + SimUsbTime::timeout * bit_);
        } else if (answer_ == SimUsbAnswer::data) {
            received_ = usb_->in_data();
            step(Phase::data_end, now + (SimUsbTime::turn + SimUsbTime::data + 8u * received_.bytes.size()) * bit_);
        } else {
            step(Phase::handshake_end, now + (SimUsbTime::turn + SimUsbTime::handshake) * bit_);
        }
    }
    void data_end(uint64_t now) {
        if (pid_ == SimUsbPid::in) {
            if (isochronous()) {
                usb_->in_ends(true);
                in_arrived();
                return;
            }
            sound_ = !suffers(SimUsbFault::in_crc);
            heard_ = !suffers(SimUsbFault::lost_ack);
            step(Phase::handshake_end, now + (sound_ ? SimUsbTime::turn + SimUsbTime::handshake : SimUsbTime::timeout) * bit_);
            return;
        }
        const bool sound = !suffers(SimUsbFault::out_crc);
        if (answer_ == SimUsbAnswer::ack) {
            answer_ = usb_->out_data(current_data1(), sending_, sound);
        }
        if (isochronous()) {
            usb_->out_ends();
            Pipe& p = *current_;
            ++p.counts.packets;
            p.counts.bytes += static_cast<uint32_t>(sending_.size());
            out_taken(p);
            return;
        }
        step(Phase::handshake_end,
             now + (answer_ == SimUsbAnswer::none ? SimUsbTime::timeout : SimUsbTime::turn + SimUsbTime::handshake) * bit_);
    }
    void handshake_end(uint64_t) {
        Pipe& p = *current_;
        if (pid_ == SimUsbPid::in && answer_ == SimUsbAnswer::data) {
            usb_->in_ends(sound_ && heard_);
            if (!sound_) {
                silence(p);
                return;
            }
            in_arrived();
            return;
        }
        if (pid_ != SimUsbPid::in && answer_ == SimUsbAnswer::ack) {
            usb_->out_ends();
        }
        if (answer_ != SimUsbAnswer::none && suffers(SimUsbFault::lost_answer)) {
            answer_ = SimUsbAnswer::none;
        }
        step(Phase::free, SimBus::now() + gap());
        switch (answer_) {
            case SimUsbAnswer::ack:
                ++p.counts.packets;
                p.counts.bytes += static_cast<uint32_t>(sending_.size());
                p.queue.front().errors = 0;
                out_taken(p);
                return;
            case SimUsbAnswer::nak:
                if (pid_ == SimUsbPid::setup) {
                    complain(p, "a setup packet answered NAK");
                }
                ++p.counts.naks;
                p.queue.front().errors = 0;
                break;
            case SimUsbAnswer::stall:
                if (pid_ == SimUsbPid::setup) {
                    complain(p, "a setup packet answered STALL");
                }
                ++p.counts.stalls;
                finish(p, SimUsbEnd::stalled);
                break;
            default:
                silence(p);
                return;
        }
    }

    bool isochronous() const { return current_->type == 1u; }
    /// The data PID the host sends or expects.
    bool current_data1() const {
        const SimUsbTransfer& t = current_->queue.front();
        if (t.control && t.stage != SimUsbTransfer::Stage::data) {
            return t.stage == SimUsbTransfer::Stage::status;
        }
        return !isochronous() && current_->data1;
    }

    /// Nothing heard: three in a row end the transfer (USB 2.0 10.2.6).
    void silence(Pipe& p) {
        step(Phase::free, SimBus::now() + gap());
        ++p.counts.silences;
        if (++p.queue.front().errors >= 3u) {
            finish(p, SimUsbEnd::failed);
        }
    }

    void in_arrived() {
        Pipe& p = *current_;
        SimUsbTransfer& t = p.queue.front();
        step(Phase::free, SimBus::now() + gap());
        t.errors = 0;
        if (received_.data1 != current_data1()) {
            ++p.counts.repeats;   // acknowledged, and not taken twice
            return;
        }
        const size_t n = received_.bytes.size();
        ++p.counts.packets;
        p.counts.bytes += static_cast<uint32_t>(n);
        if (n > p.most) {
            complain(p, "a packet longer than the endpoint's largest");
        }
        if (t.control && t.stage == SimUsbTransfer::Stage::status) {
            if (n != 0u) {
                complain(p, "a status stage with bytes in it");
            }
            finish(p, SimUsbEnd::done);
            return;
        }
        p.data1 = !p.data1;
        t.in.insert(t.in.end(), received_.bytes.begin(), received_.bytes.end());
        if (t.in.size() > t.want) {
            complain(p, "more bytes than were asked for");
        }
        if (n < p.most || t.in.size() >= t.want) {
            if (t.control) {
                t.stage = SimUsbTransfer::Stage::status;
            } else {
                finish(p, SimUsbEnd::done);
            }
        }
    }

    /// An OUT or a SETUP acknowledged.
    void out_taken(Pipe& p) {
        SimUsbTransfer& t = p.queue.front();
        step(Phase::free, SimBus::now() + gap());
        if (t.control && t.stage == SimUsbTransfer::Stage::setup) {
            p.data1 = true;
            t.stage = t.setup.length != 0u ? SimUsbTransfer::Stage::data : SimUsbTransfer::Stage::status;
            return;
        }
        if (t.control && t.stage == SimUsbTransfer::Stage::status) {
            finish(p, SimUsbEnd::done);
            return;
        }
        p.data1 = !p.data1;
        t.sent += sending_.size();
        if (t.sent < t.out.size()) {
            return;
        }
        if (t.control) {
            t.stage = SimUsbTransfer::Stage::status;
            return;
        }
        if (t.zero_ends && !t.zero_sent && sending_.size() == p.most) {
            t.zero_sent = true;
            return;
        }
        finish(p, SimUsbEnd::done);
    }

    void finish(Pipe& p, SimUsbEnd how) {
        SimUsbTransfer t = std::move(p.queue.front());
        p.queue.pop_front();
        t.end = how;
        if (t.done) {
            t.done(t);
        }
    }

    bool suffers(SimUsbFault what) {
        for (Fault& f : faults_) {
            if (f.what == what && f.endpoint == current_->number && f.count != 0u) {
                if (f.after != 0u) {
                    --f.after;
                    return false;
                }
                --f.count;
                return true;
            }
        }
        return false;
    }
    void complain(const Pipe& p, const std::string& what) const {
        SimBus::breach("host, endpoint " + std::to_string(p.number & 0x0Fu) + ((p.number & 0x80u) != 0u ? " IN: " : ": ") + what);
    }

    // ---- the enumeration ------------------------------------------------------

    static UsbSetup get(uint8_t type, uint8_t index, uint16_t length) {
        return {.request_type = 0x80, .request = UsbRequest::get_descriptor,
                .value = static_cast<uint16_t>(type << 8 | index), .index = static_cast<uint16_t>(type == UsbDescriptorType::string && index != 0u ? 0x0409u : 0u),
                .length = length};
    }
    /// What a computer asks: the device descriptor, an address, the device
    /// descriptor again, the configuration's head and the whole of it, the
    /// product's name, the configuration set.
    void enumerate() {
        ++enumerations_;
        control(get(UsbDescriptorType::device, 0, 64), {}, [this](SimUsbTransfer& t) {
            if (!good(t, 8)) {
                return;
            }
            const auto give = static_cast<uint8_t>(1u + enumerations_ % 120u);
            control({.request_type = 0x00, .request = UsbRequest::set_address, .value = give, .index = 0, .length = 0}, {},
                    [this, give](SimUsbTransfer& a) {
                        if (!good(a, 0)) {
                            return;
                        }
                        address_ = give;
                        recovered_at_ = SimBus::now() + 2u * ms_;   // USB 2.0 9.2.6.3
                        control(get(UsbDescriptorType::device, 0, 18), {}, [this](SimUsbTransfer& d) { got_device(d); });
                    });
        });
    }
    void got_device(SimUsbTransfer& d) {
        if (!good(d, 18)) {
            return;
        }
        device_ = d.in;
        control(get(UsbDescriptorType::configuration, 0, 9), {}, [this](SimUsbTransfer& c) {
            if (!good(c, 9)) {
                return;
            }
            const auto total = static_cast<uint16_t>(c.in[2] | (c.in[3] << 8));
            control(get(UsbDescriptorType::configuration, 0, total), {}, [this, total](SimUsbTransfer& w) {
                if (!good(w, total)) {
                    return;
                }
                configuration_ = w.in;
                control(get(UsbDescriptorType::string, device_[15], 255), {}, [this](SimUsbTransfer& s) {
                    product_.clear();
                    for (size_t i = 2; i + 1 < s.in.size(); i += 2) {
                        product_ += static_cast<char>(s.in[i]);
                    }
                    configure(configuration_[5], [this](SimUsbTransfer& set) {
                        if (good(set, 0)) {
                            open_pipes();
                            state_ = State::configured;
                        }
                    });
                });
            });
        });
    }
    /// A step that failed starts the whole again, three times at most.
    bool good(const SimUsbTransfer& t, size_t least) {
        if (t.end == SimUsbEnd::done && t.in.size() >= least) {
            return true;
        }
        if (t.end != SimUsbEnd::gone && ++failures_ < 3u) {
            start_reset();
        }
        return false;
    }
    void open_pipes() {
        for (size_t at = 0; at + 1u < configuration_.size() && configuration_[at] >= 2u; at += configuration_[at]) {
            if (configuration_[at + 1u] == UsbDescriptorType::endpoint) {
                Pipe& p = pipe(configuration_[at + 2u]);
                p.type = configuration_[at + 3u] & 3u;
                p.most = static_cast<uint16_t>(configuration_[at + 4u] | (configuration_[at + 5u] << 8));
            }
        }
    }

public:
    /// A pipe opened by hand, for a device brought up without a stack: the
    /// descriptor's transfer type (1 isochronous, 2 bulk, 3 interrupt).
    void open_pipe(uint8_t endpoint_address, uint8_t type, uint16_t most) {
        Pipe& p = pipe(endpoint_address);
        p.type = type;
        p.most = most;
        p.data1 = false;
    }

private:
    Block* usb_;
    uint32_t ms_ = 48'000;
    uint32_t bit_ = 4;
    State state_ = State::detached;
    State resumed_ = State::configured;
    Phase phase_ = Phase::quiet;
    uint64_t at_ = SimBus::never;
    uint64_t sof_at_ = SimBus::never;
    uint64_t recovered_at_ = 0;
    uint16_t frame_ = 0;
    uint8_t address_ = 0;
    uint8_t target_ = 0;
    uint32_t resets_ = 0;
    uint32_t enumerations_ = 0;
    uint32_t failures_ = 0;
    uint32_t hold_ = 0;
    bool suspend_asked_ = false;
    size_t turn_ = 0;
    std::array<Pipe, 32> pipes_{};
    Pipe* current_ = nullptr;
    SimUsbPid pid_ = SimUsbPid::out;
    SimUsbAnswer answer_ = SimUsbAnswer::none;
    std::vector<uint8_t> sending_{};
    SimUsbPacket received_{};
    bool sound_ = true;
    bool heard_ = true;
    std::vector<Fault> faults_{};
    std::vector<uint8_t> device_{};
    std::vector<uint8_t> configuration_{};
    std::string product_{};
};

} // namespace brio
