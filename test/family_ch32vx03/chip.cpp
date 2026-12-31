// Chip table smoke TU: the first layer of the family's tables, and the one
// thing a table routes that an STM32's does not - the COLUMN of pads an
// instance speaks on, through st_route() (st/chip.hpp).
#include "ch32vx03/afio.hpp"
#include "ch32vx03/chip.hpp"

using namespace brio;

static_assert(StChip<Ch32vx03Chip>);

/// A block's table as a driver would meet it: USART2 and its remap field.
struct Routed : Ch32vx03Chip {
    template <uint8_t n>
    static bool route(uint8_t column) {
        return Afio::remap(afio_usart_remap(n), column);
    }
};
static_assert(StChip<Routed>);

bool routed(uint8_t column) { return st_route<Routed, 2>(column); }
static_assert(Routed::pads_by_column);
