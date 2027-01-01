// The pads each package of the STM32H5 bonds, as rows (../rows.hpp): compiled
// with BRIO_STM32H5_PACKAGE_PINS, once for each package.

#include "../rows.hpp"
#include "stm32h5/device_tables.hpp"

using namespace brio;

namespace {

consteval tables::Rows build() {
    tables::Rows r;
    tables::bonded_rows(r, package_pads_read, package_port_pads);
    r.read("VREF+", package_pads_read);
    if (package_pads_read) {
        r.fact("VREF+", "pad", vref_plus_pad);
    }
    return r;
}

} // namespace

ST_TABLES_ROWS(build);
