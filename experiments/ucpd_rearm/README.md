# ucpd_rearm - what connects the STM32G0's dead-battery pull-down again

A bench experiment on the STM32G0B1CB - STM32H523CE pair, as it is wired
for the pair's suites; no wire is moved. The question: once
SYSCFG_CFGR1.UCPD1_STROBE has released the Type-C dead-battery pull-down
on PA8 and PB15, does any system reset connect it again while the arming
pad (PA9 for PA8, PA10 for PB15; DS13560 table 12, note 4) is high, or
only a power-on (RM0444 8.1.1)? And what does the arming pad do before
the strobe?

## The two halves

- `experiments/ucpd_rearm/stm32g0/ucpd_rearm.cpp` (board type `g0b1cb`): reads PA8 and PB15
  under their own pull-ups set by RAW register stores - every brio pin
  verb on those pads releases the pull-down first, so none can be the
  apparatus - at boot, after the clock and the console and before
  anything else, and on request; reads PA9 and PA10 with no pull; spends
  the strobe (`s`) and makes a system reset (`r`, SYSRESETREQ). The boot
  line prints RCC_CSR's reset flags and whether SYSCFG's clock gate was
  open.
- `experiments/ucpd_rearm/stm32h5/ucpd_hold.cpp` (board type `h523ce`): drives its PA3 and PA2,
  the pair's serial wires to the G0's PA9 and PA10, high (`h`), low (`l`)
  or not at all (`z`), through the G0's resets.

Both are discovered by their family's project like any app:
`brio flash <board> ucpd_rearm` for the G0B1CB, `brio flash <board> ucpd_hold` for the H523CE; consoles at
115200.

## The result

Each run: the H523 sets the level, the G0 spends the strobe, then resets
itself, then reads at boot. Twenty runs, ten each way:

- arming pads HIGH through the reset: PA8 and PB15 read HIGH at boot,
  10 runs of 10 (RCC_CSR 0x14000000, SFTRSTF and PINRSTF);
- arming pads LOW through the reset, raised by the H523 after the boot,
  then read: HIGH, 10 of 10.

These runs had no pull-down standing beside them, since only a power-on
puts one there. The run below, one power cycle, is the control: the same
raw reading, with the H523 setting the arming pads.

| step | arming pads | PA8, PB15 |
|---|---|---|
| boot after the power-on, and `m` | analog on the H523, read low | 0, 0 (both readings) |
| before the strobe | driven low | 1, 1 (2 of 2) |
| before the strobe | driven high | 0, 0 (3 of 3) |
| before the strobe | analog again, after high | 0, 0 (2 of 2) |
| `s`, the strobe | driven high | 1, 1 |
| `r`, a system reset: the boot reading, and `m` | driven high | 1, 1 (both readings) |

So a power-on connects the pull-down, the strobe releases it, and a
system reset does not connect it again. Before the strobe the pull-down
stands unless the arming pad is held low: an unconnected one is enough.

## After a power-on (the sequence of that run)

With the two images flashed, the G0B1CB unpowered by its USB-C and the
H523 left at `z`:

1. `brio console <board>` for each board: open both consoles.
2. On the H523: `z` (its PA2/PA3 analog, so nothing feeds the unpowered
   G0's pads).
3. Power the G0B1CB on (its USB-C cable back in).
4. On the H523: `l`, `h` and `z` in turn, an `m` on the G0 after each:
   PA8 and PB15 read 1 under `l`, 0 under `h` and `z`.
5. On the H523: `h`; on the G0: `m`. Expected PA8 0 and PB15 0: the
   pull-down stands.
6. On the G0: `s`. Expected PA8 1 and PB15 1: the strobe released it.
7. On the G0: `r`, then read the boot line: expected PA8 1 and PB15 1.
8. On the H523: `z`; then `brio flash <board> console` on each board
   (its own `console` app).
