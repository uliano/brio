# NvJournal: small values kept in flash

This page decides how a program keeps a handful of small values (a
calibration offset, a mode, a counter) on a part that has no EEPROM,
in flash that erases by the kilobyte and programs each cell once, so
that a value rewritten a thousand times costs neither a thousand
erases nor the previous value while the new one is going down; and
how a panic handler, with interrupts masked for good, can still save a
record through a reserve that needs no erase. It is written for an
embedded programmer who has emulated an EEPROM in flash by hand. The
journal is `util/nv_journal.hpp` (the journal and the `JournalPanic`
reporter), over the same `FlashMedia` contract
[nv-heap.md](nv-heap.md) describes, with `util/crc.hpp` underneath it
and `host/sim_flash.hpp` as the media the host tests run it on. The
SAM C21 backend is `RwweeJournalZone` in `samc21/nvm_flash.hpp`,
described in [the SAM C21 NVM page](../samc21/nvm.md). Reference test
suites: `test_nv_journal` on the host, `test_samc_journal` on the
bench.

The smallest use: `mount()` once at boot, then `save(id, bytes)` and
`load(id, bytes)` from the loop. The prerequisite that decides
correctness: **an ordinary `save()` may erase, and so may wait for a
whole erase; only `save_reserved()` is legal from a panic handler**,
and it is legal because every ordinary save leaves the reserve it
spends.

## What it is for

[nv-heap.md](nv-heap.md) names two needs and one storage class each:
a handful of small values, rewritten often, belong in the EEPROM; a
table belongs somewhere else. NvHeap is the second one.

This is the first one, on a part where the sentence's EEPROM does not
exist. An AVR Dx has a real byte-granular EEPROM and
`util/nv_record.hpp` speaks it. A SAM C21 has none (what its data sheet
calls "EEPROM emulation" is rows of ordinary flash), and an STM32G0
has none either. Everything those parts want to remember has to live
in flash, which erases in kilobytes and programs each cell once, and
the whole difficulty is that a value rewritten a thousand times must
not cost a thousand erases of the same row nor lose the previous value
while the new one is going down.

NvJournal is exactly that, and nothing else. It is not a heap: there
is no address handed out and no block. It is not a log: there is no
history, only a current value per id.

## The two halves

The journal's region is the top `2 x half_pages` erase units of the
media, anchored to `Media::flash_end`, that is to the silicon and not
to the linker, for the same reason the heap's map home is. It is split
into two halves that alternate wholesale.

Entries are appended into the active half, one write cell at a time,
never rewritten. When an append plus the reserve no longer fits, a
collection copies the latest value of every live id into the freshly
erased other half and erases the old one.

That is the heap's map-pair argument one size up ([nv-heap.md](nv-heap.md):
the old copy rules until the new one is entirely written and verified),
and the same three properties fall out of it with no defensive code:

- **atomicity**: the old half rules until the new data is entirely
  down;
- **no rewriting**: every cell is programmed once between erases,
  which is the ECC discipline an STM32G0's double word requires;
- **wear sharing**: the two halves alternate by construction, and a
  save costs one program cell rather than an erase.

## Sequence numbers decide, the CRC judges

Every entry carries a monotonically increasing 32-bit sequence number
and a CRC-16 over its own header and payload. Two rules follow from
that and they are the whole recovery logic:

- the current value of an id is the **highest-seq entry with a valid
  CRC**, wherever it lies;
- the **active half is the one holding the highest-seq valid entry**
  of all, and when both halves hold entries a collection was
  interrupted: the newer half is its destination, ids whose latest
  still lives in the other one are copied over, and then the other one
  is erased.

Those two resolve every state a power loss can leave, and none of
them is a special case in the code:

| Cut where | What is on the flash | What the rules do |
|-----------|----------------------|-------------------|
| mid-append | a torn entry that fails its CRC | it is stepped over; the previous value of that id still rules |
| mid-collection, before the source is erased | both halves, destination newer | the copy is resumed, then the source is erased |
| while erasing the source | destination has everything | nothing to copy; the erase is finished |
| while erasing the destination (a half is one or more erase units, so that erase is not one hardware operation either) | stale survivors there, older than the source | the source is the newer half, so it is the destination; every live id was copied into it at the previous collection, so again nothing to copy and the stale half is erased |

## The entry format

One entry is a header plus a payload, rounded up to whole write cells
and never spanning a half boundary. The header is little-endian
throughout and its offsets are `static_assert`ed constants that the
host suite pins byte for byte:

| Offset | Field | |
|--------|-------|--|
| 0 | magic | `'N','J'` |
| 2 | id | the application's name for the value |
| 3 | length | payload bytes, at most `max_payload` |
| 4 | seq | the sequence number, little-endian |
| 8 | crc | CRC-16/CCITT-FALSE over bytes 0..7 and then the payload |
| 10 | reserved | |
| 12 | payload | then 0xFF padding to a whole write cell |

The checksum covers everything that is not itself and not padding,
which is what makes a half-written entry recognizable rather than
plausible.

## Mount is read-only

`mount()` walks both halves, builds the id index in RAM and reports
what it found: the live ids, the active half, the highest sequence
number, and how many torn entries it stepped over. It costs no erase
and no program: booting is free, exactly as it is for the heap.

A torn tail is reported, not treated as an error: it is the atomicity
working. A collection left unfinished by a power loss is likewise
noted at mount and completed by the next ordinary `save()`, never by
the boot path; a boot must not be the thing that spends an erase.

The geometry guard is the heap's: a zone floor above the journal home
means the running image's own bytes are sitting where an entry would
be programmed, and the mount is refused with a distinct status and no
write of any kind.

## The panic reserve

This is the design's centrepiece and the reason the journal is not
just "append until full".

An ordinary `save()` collects early. It leaves the active half with
room for at least one more maximum-size entry in cells that are
already erased, and that room is a guarantee checked by arithmetic
rather than hoped for: the geometry `static_assert` requires

    (max_ids + 2) x max_entry_cells <= half_cells

that is, `max_ids` maximum-size entries (the worst case a collection
can leave), plus the one being written, plus the reserve.

`save_reserved()` spends exactly that room: no collection, no erase,
one bounded polled program. That is what makes it legal from a panic
handler, where interrupts are masked for good, the kernel will never
run again, and an erase would be an unbounded wait on a supply that
may be dying. The reserve is one entry: a second `save_reserved()` in
the same failure finds no room and returns false, which is honest,
since after a panic the program writes nothing else either; the next
boot's ordinary save restores the reserve.

`JournalPanic` is the reporter built on it: `util/persistent_panic.hpp`'s
shape over flash instead of over an EEPROM record. `report()` writes
through the reserve; `take()` runs at the next boot, where an erase is
affordable, and consumes the record by saving a cleared one through
the ordinary save, which also restores the reserve for the next
failure. The journal is reached through a reference template
parameter, because a journal is an object with a RAM index and the
application owns it, where an `NvStore` is static.

## The two spellings, and why they stay apart

`NvRecord` speaks a real EEPROM: byte-granular, rewrite in place, write
only the bytes that changed. `NvJournal` speaks flash: cells written
once between erases, a new entry per save, a collection when the half
fills. They solve the same problem and share nothing of the mechanism.

Unifying them under one concept is deliberately not done. A common
`save(id, span)` / `load(id, span)` facade would have to hide exactly
the things a caller has to know (what a write costs, whether it can
wait, whether there is a bounded path safe from a panic handler), and
brio does not yet have a consumer that needs the same source to run
over both. The question is open now that the STM32G0 runs the journal
too, and it stays a question until a real cross-target application
asks it; until then two spellings, each honest about its silicon, is
the smaller lie.

### The EEPROM spelling's store: a byte, and a run where the silicon writes one

`NvStore` (`util/nv_record.hpp`) is the store the EEPROM spelling
stands on: static functions that read a byte, start writing one, say
whether the store is ready, wait for it with a bound, and release what
the writes armed; `NvPacedStore` adds the ready interrupt the writer
active object paces itself by. Its unit is the byte, and on an EEPROM
with a page buffer the byte is the degenerate case: an operation
writes any subset of a page in the time one byte takes.

So the contract has an optional refinement, `NvRunStore`:
`run_room(a)`, the bytes from `a` to the end of the store's write
unit, the longest run one operation writes from there; and
`write_run(a, src, n)`, which starts that one operation for
`1 <= n <= run_room(a)` and refuses, starting nothing, a run past its
room. Every writer asks for it at compile time
(`if constexpr (NvRunStore<S>)`) and takes it when it is offered:
`NvRecord::store` and the writer active object find the first byte
that differs, the last one that differs within that byte's room, and
write that run, an operation per write unit the change touches
instead of one per byte, the same bytes stored and the same count
returned. `NvRecord` writes its magic byte, the one that makes the
record valid, last and in an operation of its own, after the rest has
landed (`util/nv_record.hpp`): nothing in the contract says the bytes
of one operation land together when the power fails during it. So
`PersistentPanic`'s eight bytes on a unit boundary are two operations
when the slot was erased or consumed, the seven after the magic and
then the magic. `NvRecord` waits for the store before every read, on
either path, and the writer active object reads only with no operation
of its own in flight, because on such silicon a read during an
operation is a bus wait that holds the CPU and its interrupts to the
operation's end. A store that does not offer the refinement is served a byte at a
time.
The byte functions keep their meaning beside the run: `write(a, b)` is
a run of one.

| stratum | the store | the run |
|---|---|---|
| avrxt, the AVR EA | `EepromStore` over NVM version 3 (`avrxt/nvm.hpp`) | offered: the page of 8 bytes, `write_run` the engine's store run (only the differing bytes loaded, the cheapest of the three operations); one operation of a page 2.73 ms, measured, and the panic record into a consumed slot two of them where the byte path takes eight ([the AVR NVM page](../avrxt/nvm.md)) |
| avrxt, the AVR DA/DB | `EepromStore` over NVM version 2 | not offered: the EEPROM writes a byte per operation there, so the room would be one; adopted in its family's phase (its document's gap list) |
| host | the suites' simulated stores | one without the refinement and one with it at any write unit: the run path proven equal to the byte path, run by run inside its room, with a power cut between any two runs |

The other families keep their small values in flash through the
journal and have no `NvStore`.

### Realizations

Common to all: `NvJournal<Media, max_ids, max_payload, half_pages>`
and `JournalPanic` over any `FlashMedia`, the entry format, the two
halves and the reserve; the header is the same file on every stratum
that has a journal. What differs is which array lends the two halves,
and whether the family needs a journal at all. A geometry written
"256 / 64" is an erase unit of 256 bytes over a write cell of 64.

| stratum | realization | beyond the contract |
|---|---|---|
| avrxt | none | this family has an EEPROM, and its small values are `NvRecord` over `EepromStore` (`util/nv_record.hpp`, `avrxt/nvm.hpp`); the journal is host-tested on this family's 512 / 2 geometry and born here with its first user |
| samc21 | `RwweeJournalZone` (`samc21/nvm_flash.hpp`), rows 28..31 of the RWWEE partition | 256 / 64, the attic the heap's rows leave; `JournalPanic` over it is the breadcrumb that survives a power loss, the `.noinit` one surviving resets alone |
| stm32g0 | `MainFlashJournalZone` (`stm32g0/nvm_flash.hpp`), the top of bank 2 | 2048 / 8; the same panic reserve, the same read-while-write property; absent on a single-bank part until the storage geometry there is decided |
| stm32f4 | none | the same reason as the heap's row: the smallest erase grain is a 16 Kbyte sector at the bottom of the bank and 128 Kbytes above it, so a half would be one or two cells and every save would stall the core for a sector's erase; and a second program into a programmed word is accepted here with no PROGERR (measured), so nothing in the array enforces the write-once cell the format leans on |
| stm32h5 | none | with the heap: flash programming waits for the NV stack's review |
| ch32v00x | `MainFlashJournalZone` (`ch32v00x/nvm_flash.hpp`), the 6 KB attic above the heap's zone | 256 / 256, so every entry costs a page and a half of twelve pages holds twelve entries; the geometry assertion sizes `max_ids` accordingly and the attic is for a handful of values; the same panic reserve, `save_reserved()` one page program with no erase, the core stalled for it |
| ch32vx03 | none | by decision, with the heap: what a program on this family gets is the band and its bounds. Two facts would shape a journal here if one were ever wanted: the erased cell reads 0xE339E339 and not 0xFF, which is exactly what the format uses to find the end of a half, and a half-word cell of the zero-wait window takes pass after pass between erases (measured on both parts, where a cell of the tail given a second pass holds neither value), so the write-once cell the format leans on is not enforced by the array either |
| ch32x035 | none | with the heap: no medium on this series |
| rp2040 | `QspiFlashJournalZone` (`rp2040/nvm_flash.hpp`), the top 16 KB of the chip | 4096 / 256, two sectors a half of thirty-two cells; the same panic reserve, `save_reserved()` one page program with no erase (1.4 ms, the window included); an ordinary save that collects erases a sector with every handler masked for it |
| rp2350 | none | by decision, with the heap: the `FlashMedia` is there (`rp2350/nvm_flash.hpp`, the top 64 kB of the external chip at 4096 / 256, the RP2040's geometry exactly) and nothing stands on it, so what a program gets is the band and its bounds. Nothing of this silicon forbids a journal, the geometry that carries one on the RP2040 being the same here; what is missing is the decision the NV stack's review owes, and a new family gets the medium and stops there |
| host | `SimFlash<Erase, Cell>` at three geometries | 256/64, 2048/8 and 512/2 (the one where a header spans cells), with power cuts at every program unit of a save and a collection |

## What a new target inherits

Nothing here is target-specific, so a new part gets the journal by
writing its own `FlashMedia` and nothing else. That claim became a
measurement when the STM32G0 arrived: its geometry (a 2 KB erase unit,
an ECC-guarded 8-byte double word programmed once) was one of the
three the host suite swept before that silicon existed, next to the
SAM C21's RWWEE array (256/64) and an AVR Dx-shaped one (512/2, where
a single entry header spans six program units), and
`stm32g0/nvm_flash.hpp`'s journal zone in the part's second flash bank
mounted, saved, collected and kept its panic reserve with no change to
the header ([the STM32G0 NVM page](../stm32g0/nvm.md)). Its bank-2
attic is the third place the read-while-write property was measured:
a save from the loop stalls nothing.

## Wear

A save costs one program cell. A collection costs one erase of every
unit of both halves plus one program cell per live id. So the erase
budget is spent once per (usable half capacity / average entry size)
saves, and the two halves wear evenly.

The number to know when choosing `max_ids` is that the usable room
between collections is `half_cells` minus the live entries minus the
reserve. At the maximum `max_ids` the geometry allows, that is one
cell: a collection at every second save. Sizing the region for twice
the ids actually stored is what buys the erase budget back.

## Not covered yet

Driver gaps, what the design does not do:

- **No delete operation.** An id that should mean "absent" says so in
  its own payload; a tombstone entry would cost the same cell and buy
  nothing. The consequence is that an id never stops being live and
  never stops being copied by a collection.
- **More distinct ids on the flash than `max_ids`.** The surplus is not
  indexed at mount and is dropped at the next collection. That is the
  right behaviour for a shrunken configuration and the wrong one for a
  typo; nothing warns.
- **No iteration in write order.** This is a set of values, not a
  log. A growing accumulator is a different structure with different
  invariants, the same choice [nv-heap.md](nv-heap.md) makes.
- **No sequence-number wrap handling.** 32 bits at one save per
  millisecond is fifty days of continuous writing and far beyond any
  flash endurance budget, so the case is unreachable rather than
  handled.

Implemented but not bench-verified:

- **A power loss in the middle of a real flash write.** The sweep that
  proves atomicity at every program unit runs on the simulated media,
  where the power switch is exact. On silicon the only crash boundary
  exercised is a software reset, which is a clean one. What would
  measure it: a power cut staged at every program unit of a save on a
  bench board, with the supply switched by the bench.
- **A torn erase on silicon.** The simulated power switch only opens
  between program units, so the states a half-erased half leaves are
  built by hand in the host suite and reasoned about here; no real
  part has been cut in the middle of an erase. The same staged power
  cut, placed inside an erase, would measure it.
