"""Host cases for the noinit guard (cli/noinit_guard.py, lint_source()):
a plain object in .noinit is refused and a volatile one passes whatever
its other words (inline, static, a template's member, an array); the
attribute after the declarator and a volatile alias are read; a pointer
to volatile, a struct with one volatile member and a volatile word in an
initializer do not pass; a subsection of .noinit is judged like .noinit;
both attribute spellings and `__section__` are read; the noinit attribute
in either spelling, a macro carrying the section and a section named
through anything but one literal are refused outright; a waiver passes
with its reason, and one trailing a declaration covers that declaration
and not the next; a section named in a comment or a string, a function
named like one and a number with digit separators before the
declaration do not mislead it. Each case is a file's text, with no file
and no compiler. Registered with ctest by test/CMakeLists.txt; run alone
with: python3 -I test/test_noinit_guard/guard_cases.py."""

import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)

from cli import noinit_guard as ng  # noqa: E402


def verdicts(text):
    return [(line, verdict) for line, _, verdict, _ in ng.lint_source(text)]


class Guard(unittest.TestCase):
    def test_plain_object_refused(self):
        self.assertEqual(verdicts('[[gnu::section(".noinit")]] inline Token token;\n'), [(1, "refused")])

    def test_volatile_object_passes(self):
        self.assertEqual(verdicts('[[gnu::section(".noinit")]] inline volatile Token token;\n'),
                         [(1, "volatile")])

    def test_static_member_and_array(self):
        text = ('struct P {\n'
                '    [[gnu::section(".noinit")]] static inline volatile PanicRecord panic_record_;\n'
                '    [[gnu::section(".noinit")]] static inline uint32_t warm_mark_[2];\n'
                '};\n')
        self.assertEqual(verdicts(text), [(2, "volatile"), (3, "refused")])

    def test_subsection_judged(self):
        self.assertEqual(verdicts('[[gnu::section(".noinit.brio_crumb")]] inline LetterCrumb c;\n'),
                         [(1, "refused")])

    def test_other_section_ignored(self):
        self.assertEqual(verdicts('[[gnu::section(".noinitial")]] int x;\n'
                                  '[[gnu::section(".ram_text")]] void f();\n'
                                  '__attribute__((section(".vectors"), used)) void (*v[2])();\n'), [])

    def test_gnu_attribute_and_dunder_spellings(self):
        self.assertEqual(verdicts('__attribute__((section(".noinit"))) volatile uint32_t w;\n'
                                  '__attribute__((__section__(".noinit"))) uint32_t u;\n'),
                         [(1, "volatile"), (2, "refused")])

    def test_attribute_after_the_declarator(self):
        self.assertEqual(verdicts('volatile Token token [[gnu::section(".noinit")]];\n'
                                  'static volatile uint32_t w __attribute__((section(".noinit")));\n'
                                  'static uint32_t p __attribute__((section(".noinit")));\n'),
                         [(1, "volatile"), (2, "volatile"), (3, "refused")])

    def test_volatile_alias(self):
        text = ('using VToken = volatile Token;\n'
                'typedef volatile uint32_t vword;\n'
                'using PToken = volatile Token*;\n'
                '[[gnu::section(".noinit")]] inline VToken token;\n'
                '[[gnu::section(".noinit")]] inline vword w;\n'
                '[[gnu::section(".noinit")]] inline PToken p;\n')
        self.assertEqual(verdicts(text), [(4, "volatile"), (5, "volatile"), (6, "refused")])

    def test_false_volatiles_refused(self):
        text = ('[[gnu::section(".noinit")]] inline volatile Token* p;\n'
                '[[gnu::section(".noinit")]] struct { volatile int a; int b; } s;\n'
                '[[gnu::section(".noinit")]] inline Token* q = (volatile Token*)0;\n')
        self.assertEqual(verdicts(text), [(1, "refused"), (2, "refused"), (3, "refused")])

    def test_noinit_attribute_refused(self):
        self.assertEqual(verdicts('[[gnu::noinit]] volatile Token t;\n'
                                  '__attribute__((noinit)) volatile uint32_t w;\n'
                                  '__attribute__((used, __noinit__)) volatile uint32_t x;\n'),
                         [(1, "refused"), (2, "refused"), (3, "refused")])

    def test_macro_refused(self):
        text = ('#define BRIO_NOINIT [[gnu::section(".noinit")]]\n'
                'volatile int unrelated;\n'
                'BRIO_NOINIT Token macro_token;\n')
        self.assertEqual(verdicts(text), [(1, "refused")])

    def test_section_not_one_literal_refused(self):
        text = ('constexpr char name[] = ".noinit";\n'
                '[[gnu::section(name)]] Token a;\n'
                '[[gnu::section(".noinit" ".x")]] volatile Token b;\n'
                '[[gnu::section(".text.vec." "x")]] void f();\n')
        self.assertEqual(verdicts(text), [(2, "refused"), (3, "refused")])

    def test_waiver_with_reason(self):
        text = ('// noinit-guard: the frame buffer, never read across a reset\n'
                '[[gnu::section(".noinit")]] inline uint16_t frame[4096];\n')
        found = ng.lint_source(text)
        self.assertEqual([(f[0], f[2], f[3]) for f in found],
                         [(2, "waived", "the frame buffer, never read across a reset")])

    def test_trailing_waiver_is_its_own_line_only(self):
        text = ('[[gnu::section(".noinit")]] inline uint16_t frame[4096];  // noinit-guard: the frame buffer\n'
                '[[gnu::section(".noinit")]] inline Token token;\n')
        found = ng.lint_source(text)
        self.assertEqual([(f[0], f[2]) for f in found], [(1, "waived"), (2, "refused")])

    def test_comment_string_and_call_are_no_declaration(self):
        text = ('// a member placed with gnu::section(".noinit") is plain here\n'
                '/* [[gnu::section(".noinit")]] Token t; */\n'
                'const char* s = "section(\\".noinit\\")";\n'
                'void post_in_section(int); int section(int); int k = section(3);\n')
        self.assertEqual(verdicts(text), [])

    def test_digit_separator_before(self):
        text = ('constexpr uint32_t magic = 0xB007\'5EEDu;\n'
                '[[gnu::section(".noinit")]] static inline uint32_t mark[2];\n')
        self.assertEqual(verdicts(text), [(2, "refused")])

    def test_declaration_over_lines(self):
        text = ('[[gnu::section(".noinit")]] inline\n'
                '    volatile Token token;\n')
        self.assertEqual(verdicts(text), [(1, "volatile")])


if __name__ == "__main__":
    unittest.main()
