// Chip table smoke TU: the first layer of the family's tables, and the one
// thing a table routes that an STM32's does not - the COLUMN of pads an
// instance speaks on, through st_route() (st/chip.hpp).
#include "ch32x035/afio.hpp"
#include "ch32x035/chip.hpp"

using namespace brio;

static_assert(StChip<Ch32x035Chip>);

/// A block's table as a driver would meet it: SPI1 and its remap field.
struct Routed : Ch32x035Chip {
    template <uint8_t n>
    static bool route(uint8_t column) {
        return n == 1u && Afio::remap(Remap::spi1, column);
    }
};
static_assert(StChip<Routed>);

bool routed(uint8_t column) { return st_route<Routed, 1>(column); }
static_assert(Routed::pads_by_column);
