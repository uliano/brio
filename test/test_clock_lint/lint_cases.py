"""Host cases for the clock lint (cli/clock_lint.py, lint_source()): the
two shapes it was written to catch on the CH32V203 - an I2C target's
init() that solves its timing from the clock through a helper of any name
and neither asserts clock_follows nor refuses, and a USB device's init()
that reads `C::hz` bare beside a rate helper that reads it under
`if constexpr (C::is_static)` with a branch for the dynamic kind - the
calibration traps (is_static inside an `if constexpr` is no guard, and
neither is a negated `requires (!C::is_static)`; the read is keyed on the
clock VALUE, not on a list of reader names, and a value taken by
reference is one), what is not a read (a forward, a `(void)`), what is a
guard (clock_follows, a static_assert of is_static), the three waiver
forms and a group left unterminated. Each case is a header's text, with no file and no compiler.
Registered with ctest by test/CMakeLists.txt; run alone with:
python3 -I test/test_clock_lint/lint_cases.py."""

import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)

from cli import clock_lint as cl  # noqa: E402


def printed(text):
    return [name for _, name in cl.lint_source(text)[0]]


def waived(text):
    return [(name, reason) for _, name, reason, _ in cl.lint_source(text)[1]]


def unused(text):
    return [reason for _, reason in cl.lint_source(text)[2]]


def errors(text):
    return [line for line, _ in cl.lint_source(text)[3]]


I2C_CLIENT = """
template <uint8_t n>
struct I2cClient {
    template <typename Clock>
    static bool init(Clock clock, const I2cAddressConfig& addr) {
        S::reset();
        const auto t = i2c_timing_for(i2c_bus_hz(clock), I2cSpeed::standard_100k);
        if (!t) {
            return false;
        }
        S::timing(*t);
        return true;
    }
};
"""

USB_DEVICE = """
struct Usbd {
    template <Platform P, typename C>
    static bool init(C) {
        static_assert(device::has_usbd, "no block");
        rate_ = delay_rate(C::hz);
        return true;
    }
    template <typename C>
    static uint32_t hclk(C clock) {
        if constexpr (C::is_static) {
            return C::hz;
        } else {
            (void)clock;
            return C::hz();
        }
    }
};
"""


class Shapes(unittest.TestCase):
    def test_target_solving_through_a_helper_of_any_name(self):
        self.assertEqual(printed(I2C_CLIENT), ["init"])

    def test_the_rate_under_is_static_in_an_if_constexpr_is_no_guard(self):
        self.assertEqual(printed(USB_DEVICE), ["init", "hclk"])

    def test_a_reader_named_nowhere(self):
        text = """
template <typename Clock>
static void init(Clock clock) { ccr_ = some_new_reader(clock) / 3u; }
"""
        self.assertEqual(printed(text), ["init"])

    def test_a_clock_taken_by_reference(self):
        text = """
template <typename Clock>
static void init(const Clock& clock) { hz_ = clock_hz(clock); }
template <typename Clock>
static void init2(Clock&& clock) { hz_ = clock_hz(clock); }
"""
        self.assertEqual(printed(text), ["init", "init2"])

    def test_a_member_of_the_value(self):
        text = """
template <typename SysClock>
void setup(SysClock c) { period_ = c.hz() / 1000u; }
"""
        self.assertEqual(printed(text), ["setup"])


class NotReads(unittest.TestCase):
    def test_a_forward_is_stripped(self):
        text = """
template <typename Clock>
static bool begin(Clock clock, uint32_t baud) { return init(clock, baud); }
"""
        self.assertEqual(printed(text), [])

    def test_void_and_unused(self):
        text = """
template <typename Clock>
static bool init(Clock clock, const Config& c = {}) { (void)clock; return configure(c); }
"""
        self.assertEqual(printed(text), [])

    def test_no_value_of_the_clock_type(self):
        text = """
template <typename C>
static constexpr uint32_t window_ns() { return 1'000'000'000UL / C::hz; }
"""
        self.assertEqual(printed(text), [])


class Guards(unittest.TestCase):
    def test_clock_follows(self):
        guarded = I2C_CLIENT.replace(
            "S::reset();",
            'static_assert(clock_follows<Clock, I2cClient>(), "list it");\n        S::reset();')
        self.assertEqual(printed(guarded), [])

    def test_a_static_assert_of_is_static(self):
        guarded = USB_DEVICE.replace(
            'static_assert(device::has_usbd, "no block");',
            'static_assert(device::has_usbd, "no block");\n        static_assert(C::is_static, "a static clock");')
        self.assertEqual(printed(guarded), ["hclk"])

    def test_a_negated_requires_is_no_guard(self):
        text = """
template <typename C>
    requires(!C::is_static)
static void init(C clock) { hz_ = clock_hz(clock); }
template <typename C>
    requires(C::is_static)
static void init2(C clock) { hz_ = clock_hz(clock); }
"""
        self.assertEqual(printed(text), ["init"])

    def test_a_static_only_helper(self):
        text = """
template <typename Clock>
static void init(Clock clock) { psc_ = tim_clock_hz(clock, false) / 1'000'000u; }
"""
        self.assertEqual(printed(text), [])


class Waivers(unittest.TestCase):
    def test_above_the_template_line(self):
        text = """
/// The rate of the bus.
// clock-lint: a rate helper, it keeps nothing
template <typename C>
constexpr uint32_t bus_hz(C clock) { return pclk_of(clock); }
"""
        self.assertEqual(printed(text), [])
        self.assertEqual(waived(text), [("bus_hz", "a rate helper, it keeps nothing")])

    def test_on_the_template_line(self):
        text = """
template <typename C>  // clock-lint: a rate helper
constexpr uint32_t bus_hz(C clock) { return pclk_of(clock); }
"""
        self.assertEqual(waived(text), [("bus_hz", "a rate helper")])

    def test_a_reason_over_two_lines(self):
        text = """
// clock-lint: the wait reads the rate index at each call
// and keeps nothing
template <typename Clock>
bool delay_us(Clock clock, uint32_t us) { return spin(rate_of(clock), us); }
"""
        self.assertEqual(waived(text), [("delay_us", "the wait reads the rate index at each call and keeps nothing")])

    def test_a_comment_between_breaks_the_waiver(self):
        text = """
// clock-lint: a rate helper
/// The rate of the bus.
template <typename C>
constexpr uint32_t bus_hz(C clock) { return pclk_of(clock); }
"""
        self.assertEqual(printed(text), ["bus_hz"])
        self.assertEqual(unused(text), ["a rate helper"])

    def test_a_group(self):
        text = """
struct Flash {
    // clock-lint-begin: the verbs read HCLK at each call and keep nothing
    template <typename Clock>
    static uint32_t erase(Clock clock, uint32_t a) { return refusal(clock) ? 1u : go(a); }

    template <typename Clock>
    static uint32_t refusal(Clock clock) { return hclk_of(clock) > 120u; }
    // clock-lint-end

    template <typename Clock>
    static uint32_t outside(Clock clock) { return hclk_of(clock); }
};
"""
        self.assertEqual(printed(text), ["outside"])
        self.assertEqual(sorted(n for n, _ in waived(text)), ["erase", "refusal"])

    def test_an_unterminated_group_waives_nothing(self):
        text = """
// clock-lint-begin: the verbs keep nothing
template <typename Clock>
static uint32_t erase(Clock clock, uint32_t a) { return hclk_of(clock) > 120u ? 1u : a; }
"""
        self.assertEqual(printed(text), ["erase"])
        self.assertEqual(errors(text), [2])

    def test_a_waiver_over_a_guarded_function_is_unused(self):
        text = """
// clock-lint: needless
template <typename Clock>
static void init(Clock clock) {
    static_assert(Clock::is_static, "static");
    hz_ = Clock::hz;
}
"""
        self.assertEqual(printed(text), [])
        self.assertEqual(unused(text), ["needless"])


if __name__ == "__main__":
    unittest.main()
