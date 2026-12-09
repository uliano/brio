"""Host cases for the vector needs guard's matching of the link map's inputs
to their own compile units (cli/vector_needs.py, judge_units()): two sources
of one name in two directories, a checkout whose path holds a space, a
library member named as the program's own unit, a member of a thin archive
with its path, and the units of the toolchain library and of an input the
program names, which vouch for no same-named input with no unit of its own.
Each case gives units (path, language, producer) and the map's inputs,
with no image and no toolchain. Registered with ctest by test/CMakeLists.txt;
run alone with: python3 -I test/test_vector_needs/needs_cases.py."""

import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)

from cli import vector_needs as vn  # noqa: E402

CXX = 0x21
C = 0x1D
GOOD = "GNU C++23 16.2.0 -mcpu=cortex-m0plus -g -Os"
G0_NONE = None


def unit(path, language=CXX, producer=GOOD):
    return {"path": path, "language": language, "producer": producer, "readable": True}


def judge(units, inputs, unjudged=()):
    return vn.judge_units(None, inputs, list(unjudged), units=units)


class Matching(unittest.TestCase):
    def test_same_name_in_two_directories(self):
        # ui/main.cpp's unit comes first in the DWARF: the top-level main.cpp
        # must not take it.
        units = [unit("/p/app/ui/main.cpp"), unit("/p/app/main.cpp")]
        inputs = ["CMakeFiles/app.dir/main.cpp.obj", "CMakeFiles/app.dir/ui/main.cpp.obj"]
        failures, _ = judge(units, inputs)
        self.assertEqual(failures, [])

    def test_checkout_path_with_a_space(self):
        units = [unit("/home/a b/brio/brio/rt/rt.cpp"), unit("/home/a b/brio/rp2040/src/apps/app.cpp")]
        inputs = ["CMakeFiles/app.dir/home/a_b/brio/brio/rt/rt.cpp.obj", "CMakeFiles/app.dir/src/apps/app.cpp.obj"]
        failures, _ = judge(units, inputs)
        self.assertEqual(failures, [])

    def test_member_named_as_the_programs_unit(self):
        # The library's member was built with no debug information: its name
        # is the program's unit's, which vouches for the program's object.
        units = [unit("/p/test/vector_needs/library_main.cpp")]
        inputs = ["CMakeFiles/x.dir/library_main.cpp.obj", "librenamed.a(library_main.cpp.obj)"]
        failures, _ = judge(units, inputs)
        self.assertEqual(len(failures), 1)
        self.assertIn("librenamed.a(library_main.cpp.obj)", failures[0])

    def test_thin_archive_member_with_its_path(self):
        units = [unit("/p/lib/a/drv.cpp"), unit("/p/lib/b/drv.cpp", producer="GNU C++23 -g1")]
        inputs = ["libthin.a(CMakeFiles/lib.dir/a/drv.cpp.obj)", "libthin.a(CMakeFiles/lib.dir/b/drv.cpp.obj)"]
        failures, _ = judge(units, inputs)
        self.assertEqual(len(failures), 1)
        self.assertIn("b/drv.cpp.obj", failures[0])
        self.assertIn("-g1", failures[0])

    def test_a_named_inputs_unit_vouches_for_no_other(self):
        units = [unit("/vendor/src/foo.cpp")]
        inputs = ["libvendor.a(foo.cpp.obj)", "CMakeFiles/app.dir/foo.cpp.obj"]
        failures, notes = judge(units, inputs, ["libvendor.a"])
        self.assertEqual(len(failures), 1)
        self.assertIn("CMakeFiles/app.dir/foo.cpp.obj", failures[0])
        self.assertEqual(len(notes), 1)

    def test_a_toolchain_members_unit_vouches_for_no_other(self):
        units = [unit("/sw/src/libgcc/libgcc2.cpp")]
        inputs = ["/sw/lib/libgcc.a(libgcc2.cpp.o)", "CMakeFiles/app.dir/libgcc2.cpp.obj"]
        failures, _ = judge(units, inputs)
        self.assertEqual(len(failures), 1)
        self.assertIn("CMakeFiles/app.dir/libgcc2.cpp.obj", failures[0])

    def test_c_unit_passes_by_its_language(self):
        units = [unit("/p/app/foo.c", language=C, producer="GNU C23 16.2.0 -g -Os")]
        failures, _ = judge(units, ["foo.o"])
        self.assertEqual(failures, [])

    def test_named_input_matched_exactly(self):
        units = []
        inputs = ["/home/me/my_app_build/libdrv.a(drv.cpp.obj)"]
        failures, _ = judge(units, inputs, ["my_app"])   # a substring of the path, not a file name
        self.assertEqual(len(failures), 1)
        failures, notes = judge(units, inputs, ["libdrv.a"])
        self.assertEqual(failures, [])
        self.assertEqual(len(notes), 1)


if __name__ == "__main__":
    unittest.main()
