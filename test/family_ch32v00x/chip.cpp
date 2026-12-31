// Chip table smoke TU: the first layer of the family's tables, and the one
// thing a table routes that an STM32's does not - the COLUMN of pads an
// instance speaks on, through st_route() (st/chip.hpp).
#include "ch32v00x/afio.hpp"
#include "ch32v00x/chip.hpp"

using namespace brio;

static_assert(StChip<Ch32v00xChip>);

/// A block's table as a driver would meet it: SPI1 and its remap field,
/// whose verb falls back to column 0, so the refusal is the table's.
struct Routed : Ch32v00xChip {
    template <uint8_t n>
    static bool route(uint8_t column) {
        if (n != 1u || column >= afio_spi1_codes) {
            return false;
        }
        Afio::remap_spi1(column);
        return true;
    }
};
static_assert(StChip<Routed>);

bool routed(uint8_t column) { return st_route<Routed, 1>(column); }
static_assert(Routed::pads_by_column);
