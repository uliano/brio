# WCH's peripherals by version (`brio/wch/`)

This directory is to WCH's CH32 parts what [`brio/st/`](../st/README.md) is to
the STM32: one driver for each VERSION of a peripheral's design, over a small
table of facts that every family writes. That page says what a version is, what
its parts are - the description, the driver, the chip's table, the model, the
suite, the page - and how one is tested. Here is only what differs.

Where a CH32 carries a block that a version of `brio/st/` describes, that driver
drives it and nothing is written here. `brio/wch/` holds the versions that WCH's
parts alone carry, and what those parts add to a version of `brio/st/`.
What decides is the behaviour: a block whose flags, sequences or timing are its
own has its driver here, even where ST's registers have the same names.

| Peripheral | CH32V003, CH32V00x | CH32V203, CH32V303 | CH32X035 |
|---|---|---|---|
| SPI, and the I2S | [v1](spi_v1.md), no I2S | [v1](spi_v1.md), the I2S on the CH32V303RC and VC | [v1](spi_v1.md), no I2S |
| I2C | [v1](i2c_v1.md), no rise time, no SMBus | [v1](i2c_v1.md) | [v1](i2c_v1.md), no rise time, of SMBus ENARP alone |
| USART | [v1](usart_v1.md) | [v1](usart_v1.md) | [v1](usart_v1.md) |

- **The version numbers are brio's own**: no outside catalogue sorts WCH's
  blocks.
- **The descriptions are compared with WCH's device headers**, which this
  repository may not carry: `ctest -R wch_registers` reads them from the
  directory that the environment variable `BRIO_WCH_HEADERS` names, and is
  skipped without it.
- **The suites** are in `test/wch/`, over the same instruments as ST's
  (`test/st/suite_tools.hpp`, `test/st/desk_<family>.hpp`); each runs on its
  model as `test/test_wch_<name>/` and on a board as `test_wch_<name>` of the
  family's project.
