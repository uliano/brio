"""Host cases for the vector names guard's judgement (cli/vector_names.py): a
handler's name against the names a part's vector table references, with no
image and no toolchain. The tables of the STM32G0 are read from its startup
sources, where the case that gave the guard its reason lives: USART2 shares
its line with the LPUART2 on one part and has it alone on another. Registered
with ctest by test/CMakeLists.txt; run alone with:
python3 -I test/test_vector_names/names_cases.py."""

import os
import re
import struct
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)

from cli import vector_names as vn  # noqa: E402


def table(family, startup):
    """The handler names one startup source writes, its comments aside."""
    with open(os.path.join(ROOT, family, "src", "glue", startup + ".cpp"), encoding="ascii") as f:
        code = re.sub(r"//[^\n]*|/\*.*?\*/", "", f.read(), flags=re.S)
    return set(re.findall(r"\b[A-Za-z0-9_]+_(?:IRQ)?Handler\b", code))


G0B1 = table("stm32g0", "startup_stm32g0b1")
G071 = table("stm32g0", "startup_stm32g071")
G031 = table("stm32g0", "startup_stm32g031")
G0 = vn.family_names("CMakeFiles/app.dir/src/glue/startup_stm32g0b1.cpp.obj")
WCH = {"usart1_handler", "systick_handler", "dma1_channel7_handler"}


def program(*defs, refs=()):
    """One input of the program: its functions' symbols, the static ones as
    (symbol, True), and the symbols it references."""
    return [("main.cpp.obj", {"table": False, "refs": set(refs),
                              "defs": [d if isinstance(d, tuple) else (d, False) for d in defs]})]


def elf(defs=(), refs=(), section=".text", addr=0, fill=b"\0" * 4):
    """A 32-bit little-endian object of one allocated section: `defs` its
    global functions, `refs` the symbols the section's relocations name. The
    smallest file read_object() reads."""
    names = [".symtab", ".strtab", ".rel" + section, section]
    strings, at = b"\0", {}
    for n in names + list(defs) + list(refs):
        if n not in at:
            at[n] = len(strings)
            strings += n.encode() + b"\0"
    symbols = bytes(16)
    for n in defs:
        symbols += struct.pack("<IIIBBH", at[n], 0, 4, 0x12, 0, 1)
    for n in refs:
        symbols += struct.pack("<IIIBBH", at[n], 0, 0, 0x10, 0, 0)
    relocs = b"".join(struct.pack("<II", 0, (1 + len(defs) + k) << 8 | 2) for k in range(len(refs)))
    bodies = [(section, 1, 2, addr, fill, 0, 0), (".symtab", 2, 0, 0, symbols, 3, 1), (".strtab", 3, 0, 0, strings, 0, 0),
              (".rel" + section, 9, 0, 0, relocs, 2, 1)]
    out, rows = b"", bytes(40)
    for name, kind, flags, address, body, link, info in bodies:
        rows += struct.pack("<IIIIIIIIII", at[name], kind, flags, address, 0x34 + len(out), len(body), link, info, 4, 0)
        out += body
    head = b"\x7fELF\1\1\1" + bytes(9) + struct.pack("<HHIIIIIHHHHHH", 1, 40, 1, 0, 0, 0x34 + len(out), 0, 52, 0, 0,
                                                       40, 5, 3)
    return head + out + rows


def archive(*members):
    """An ar archive of [(name, bytes)]."""
    out = b"!<arch>\n"
    for name, body in members:
        out += ("%-16s%-12d%-6d%-6d%-8s%-10d`\n" % (name + "/", 0, 0, 0, "644", len(body))).encode() + body
        out += b"\n" if len(body) & 1 else b""
    return out


class Names(unittest.TestCase):
    def judge(self, names, *defs, refs=(), family=()):
        return vn.judge(names, program(*defs, refs=refs), family)

    def test_the_tables_differ_as_the_cases_need(self):
        self.assertIn("USART2_LPUART2_IRQHandler", G0B1)
        self.assertNotIn("USART2_IRQHandler", G0B1)
        self.assertIn("USART2_IRQHandler", G071)
        self.assertNotIn("USART2_LPUART2_IRQHandler", G071)

    def test_the_alone_name_on_the_shared_line(self):
        # Another part's table holds the name, and yet it is a wrong one
        # here: USART2 exists and interrupts, under another name.
        refused, absent = self.judge(G0B1, "USART2_IRQHandler", family=G0)
        self.assertEqual([(r[0], r[3]) for r in refused], [("USART2_IRQHandler", "USART2_LPUART2_IRQHandler")])
        self.assertIn("no slot", refused[0][2])
        self.assertEqual(absent, set())

    def test_the_shared_name_on_the_line_alone(self):
        refused, _ = self.judge(G071, "USART2_LPUART2_IRQHandler", family=G0)
        self.assertEqual([(r[0], r[3]) for r in refused], [("USART2_LPUART2_IRQHandler", "USART2_IRQHandler")])

    def test_the_shared_name_of_another_parts_channels(self):
        # Neither name holds the other's words: the DMA1 and its channels 4
        # and 5 are on both parts.
        self.assertIn("DMA1_Ch4_5_DMAMUX1_OVR_IRQHandler", G031)
        self.assertIn("DMA1_Ch4_7_DMAMUX1_OVR_IRQHandler", G071)
        refused, absent = self.judge(G031, "DMA1_Ch4_7_DMAMUX1_OVR_IRQHandler", family=G0)
        self.assertEqual([(r[0], r[3]) for r in refused],
                         [("DMA1_Ch4_7_DMAMUX1_OVR_IRQHandler", "DMA1_Ch4_5_DMAMUX1_OVR_IRQHandler")])
        self.assertEqual(absent, set())
        refused, absent = self.judge(G071, "DMA1_Ch4_5_DMAMUX1_OVR_IRQHandler", family=G0)
        self.assertEqual([(r[0], r[3]) for r in refused],
                         [("DMA1_Ch4_5_DMAMUX1_OVR_IRQHandler", "DMA1_Ch4_7_DMAMUX1_OVR_IRQHandler")])
        self.assertEqual(absent, set())

    def test_the_peripherals_a_name_names(self):
        self.assertEqual(vn.units("USART3_4_LPUART1_IRQHandler"),
                         {("USART3", None), ("USART4", None), ("LPUART1", None)})
        self.assertEqual(vn.units("dma1_channel4_handler"), {("DMA1", 4)})
        self.assertEqual(vn.units("DMA1_Ch4_7_IRQHandler"), {("DMA1", k) for k in (4, 5, 6, 7)})
        self.assertEqual(vn.units("exti9_5_handler"), {("EXTI%d" % k, None) for k in (5, 6, 7, 8, 9)})
        # What both report is not what both are.
        self.assertFalse(vn.served("TIM8_BRK_TIM12_IRQHandler", {"TIM1_BRK_TIM9_IRQHandler"}))
        self.assertFalse(vn.served("CAN2_RX0_IRQHandler", {"CAN1_RX0_IRQHandler"}))
        self.assertFalse(vn.served("OTG_HS_WKUP_IRQHandler", {"OTG_FS_WKUP_IRQHandler"}))
        self.assertFalse(vn.served("dma2_channel8_handler", {"dma2_channel1_handler", "dma1_channel8_handler"}))

    def test_the_programs_own_functions(self):
        # Functions of the form that the program calls, in C++ and in C: no
        # vector's, and no finding.
        for own in ("_Z13Error_Handlerv", "Error_Handler", "HAL_UART_IRQHandler"):
            self.assertEqual(self.judge(G0B1, own, refs=(own,), family=G0), ([], set()), own)
        self.assertEqual(self.judge(G0B1, ("_ZL13Error_Handlerv", True), family=G0), ([], set()))
        # Referred to by nothing, it may be a handler misspelt.
        self.assertEqual([r[0] for r in self.judge(G0B1, "SUPC_Handler", family=G0)[0]], ["SUPC_Handler"])
        # A name of the family's startup code is judged whoever calls it.
        refused, _ = self.judge(G0B1, "USART2_IRQHandler", refs=("USART2_IRQHandler",), family=G0)
        self.assertEqual([r[0] for r in refused], ["USART2_IRQHandler"])

    def test_a_right_name_passes(self):
        self.assertEqual(self.judge(G0B1, "USART2_LPUART2_IRQHandler", "SysTick_Handler", "main", family=G0),
                         ([], set()))

    def test_a_name_no_part_has(self):
        refused, absent = self.judge(G0B1, "USART99_IRQHandler", family=G0)
        self.assertEqual(len(refused), 1)
        self.assertEqual(absent, set())

    def test_another_parts_peripheral(self):
        # A peripheral this part does not have cannot interrupt: named, not
        # refused.
        refused, absent = self.judge(WCH, "tim8_up_handler", family=WCH | {"tim8_up_handler"})
        self.assertEqual((refused, absent), ([], {"tim8_up_handler"}))
        refused, _ = self.judge(WCH, "tim8_up_handler", family=WCH)
        self.assertEqual(len(refused), 1)

    def test_a_right_name_that_cxx_mangled(self):
        refused, _ = self.judge(G0B1, "_Z15SysTick_Handlerv", family=G0)
        self.assertEqual([r[0] for r in refused], ["SysTick_Handler"])
        self.assertIn('extern "C"', refused[0][2])

    def test_a_right_name_made_static(self):
        refused, _ = self.judge(G0B1, ("SysTick_Handler", True), family=G0)
        self.assertEqual([r[2] for r in refused], ["is defined static"])

    def test_a_member_is_no_handler(self):
        self.assertEqual(self.judge(G0B1, "_ZN3app17USART2_IRQHandlerEv", family=G0), ([], set()))

    def test_the_loose_form_takes_ordinary_functions(self):
        # `_handler` ends many a name: refused only where nothing refers to
        # it and the C name is the table's kind.
        self.assertEqual(self.judge(WCH, "_Z14button_handlerv", ("line_handler", True)), ([], set()))
        self.assertEqual(self.judge(WCH, "button_handler", refs=("button_handler",)), ([], set()))
        self.assertEqual([r[0] for r in self.judge(WCH, "usart9_handler")[0]], ["usart9_handler"])

    def test_a_vendors_form_on_a_part_of_other_names(self):
        refused, _ = self.judge(WCH, "USART1_IRQHandler")
        self.assertEqual([(r[0], r[3]) for r in refused], [("USART1_IRQHandler", "usart1_handler")])

    def test_a_name_the_chips_header_expands(self):
        table, macros = {"isr_irq20", "isr_systick"}, {"isr_uart0": "isr_irq20"}
        one = program("isr_uart0")
        refused, _ = vn.judge(table, one, {"isr_uart0"}, macros)
        self.assertEqual([(r[0], r[3]) for r in refused], [("isr_uart0", "isr_irq20")])
        self.assertIn("intctrl.h", refused[0][2])
        refused, _ = vn.judge(table, program("isr_uart9"), {"isr_uart0"}, macros)
        self.assertEqual([(r[0], r[3]) for r in refused], [("isr_uart9", "isr_uart0")])
        macros = vn.macro_names("CMakeFiles/app.dir/src/glue/startup_rp2040.cpp.obj")
        self.assertEqual(macros["isr_uart0"], "isr_irq20")

    def test_the_maps_inputs(self):
        text = ("Archive member included to satisfy reference by file (symbol)\n\n"
                "/t/lib/libgcc.a(_udivsi3.o)   a.obj (__aeabi_uidiv)\n\n"
                "Memory Configuration\n\n"
                "LOAD CMakeFiles/app.dir/a.obj\nLOAD /t/lib/libgcc.a\nLOAD linker stubs\n")
        self.assertEqual(vn.map_inputs(text), (["CMakeFiles/app.dir/a.obj"], [("/t/lib/libgcc.a", "_udivsi3.o")]))


class Images(unittest.TestCase):
    """check() over an image and its map written here: a vector table, one
    program object, one archive."""

    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)
        self.put("startup_none.obj", elf(refs=("SysTick_Handler",), section=".vectors"))
        self.put("main.obj", elf(defs=("SysTick_Handler",)))
        self.put("lib.a", archive(("a.o", elf(defs=("first",))), ("a.o", elf(defs=("second",)))))
        self.put("app.elf", elf(addr=0x08000000))
        self.put("firmware-app.map", self.map())

    def put(self, name, body):
        with open(os.path.join(self.dir.name, name), "wb") as f:
            f.write(body if isinstance(body, bytes) else body.encode())

    def map(self, size=4):
        return ("Archive member included to satisfy reference by file (symbol)\n\n"
                "lib.a(a.o)   main.obj (first)\n\nMemory Configuration\n\n"
                "LOAD startup_none.obj\nLOAD main.obj\nLOAD lib.a\n\n"
                ".text           0x08000000        0x%x\n" % size)

    def check(self):
        failures, _, _ = vn.check(os.path.join(self.dir.name, "app.elf"))
        return "\n".join(failures)

    def age(self, name, seconds):
        p = os.path.join(self.dir.name, name)
        t = os.path.getmtime(p) + seconds
        os.utime(p, (t, t))

    def test_the_image_passes(self):
        self.assertEqual(self.check(), "")

    def test_two_members_of_one_name(self):
        for pair in (("USART99_IRQHandler", "second"), ("first", "USART99_IRQHandler")):
            self.put("lib.a", archive(*[("a.o", elf(defs=(n,))) for n in pair]))
            self.age("app.elf", 1)
            self.assertIn("USART99_IRQHandler", self.check())

    def test_an_image_missing_or_not_the_maps(self):
        self.put("firmware-app.map", self.map(size=8))
        self.assertIn("another link's", self.check())
        os.remove(os.path.join(self.dir.name, "app.elf"))
        self.assertIn("the image does not read", self.check())

    def test_an_input_written_after_the_image(self):
        self.age("main.obj", 60)
        self.assertIn("written after", self.check())

    def test_an_input_that_cannot_be_read(self):
        for broken in (lambda: self.put("main.obj", b"\x7fELF"), lambda: self.put("lib.a", b"!<arch>\nshort"),
                       lambda: os.remove(os.path.join(self.dir.name, "main.obj"))):
            self.setUp()
            broken()
            self.age("app.elf", 1)
            self.assertIn("unread", self.check())


if __name__ == "__main__":
    unittest.main(verbosity=1)
