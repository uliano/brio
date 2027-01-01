// The pads each package of the STM32G4 bonds, as rows (../rows.hpp): compiled
// with BRIO_STM32G4_PACKAGE_PINS, once for each package.

#include "../rows.hpp"
#include "stm32g4/device_tables.hpp"

using namespace brio;

namespace {

consteval tables::Rows build() {
    tables::Rows r;
    tables::bonded_rows(r, package_pads_read, package_port_pads);
    return r;
}

} // namespace

ST_TABLES_ROWS(build);
