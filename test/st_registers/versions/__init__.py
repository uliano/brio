"""Where each version's registers are in ST's device headers and SVD files,
and where one of those files is known to be wrong or to use another name:
one file a version, named as its description in brio/st/regs/, that sets
`version` to a Version.

The manual decides. A record of a disagreement carries the section that
does, so that a reader can check it, and compare.py fails on a record that
no longer matches anything.
"""

import copy
import glob
import os


class Known:
    """One disagreement: in which source (a header's name, or an SVD's name
    and its peripheral, `*` allowed), on which register and field (a field
    of "" is the register itself), of which kind - "absent" (described, not
    in the source), "extra" (in the source, not described), "position",
    "reset", "access" - and why the description is right. `value`, for a
    "reset", is the one the source gives: another there is then a new
    disagreement."""

    def __init__(self, source, register, field, what, why, value=None):
        self.source, self.register, self.field, self.what, self.why = source, register, field, what, why
        self.value = value


class Version:
    """families: the families that carry the version.
    instances: the SVD's peripherals, as a regular expression.
    prefixes: what the header's field macros start with.
    structs: the header's structs, each (name, offset in the block, copies,
    stride, number of the first copy).
    registers: a register the header's macros spell otherwise, as
    {ours: [theirs, ...]}.
    names: a field the headers or the SVD spell otherwise, as
    {"REGISTER.THEIRS": "OURS"}.
    elsewhere: a family whose files give the block another name (the
    STM32F4's FMPI2C), as {family: {"instances": ..., "prefixes": ...,
    "structs": ...}}.
    files: the headers and the SVD files that count, by name, as a regular
    expression: for a version some parts of a family carry and others not.
    windows: an SVD's peripherals that are each a part of the block, as
    {regular expression: (offset in the block, size)}.
    known: the disagreements."""

    def __init__(self, families, instances, prefixes, structs, registers=None, names=None, known=(),
                 elsewhere=None, files=".*", windows=None):
        self.families, self.instances, self.prefixes = families, instances, prefixes
        self.structs = structs
        self.registers, self.names, self.known = registers or {}, names or {}, list(known)
        self.elsewhere = elsewhere or {}
        self.files = files
        self.windows = windows or {}

    def within(self, family):
        """This version with the names that family's files give it."""
        there = copy.copy(self)
        for what, value in self.elsewhere.get(family, {}).items():
            setattr(there, what, value)
        return there


def load():
    """Every version stated beside this file, by name."""
    out = {}
    for path in sorted(glob.glob(os.path.join(os.path.dirname(os.path.abspath(__file__)), "*.py"))):
        name = os.path.splitext(os.path.basename(path))[0]
        if name == "__init__":
            continue
        words = {"Known": Known, "Version": Version}
        with open(path, encoding="ascii") as f:
            exec(compile(f.read(), path, "exec"), words)
        out[name] = words["version"]
    return out


VERSIONS = load()
