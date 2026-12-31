// mcu: ch32v203f6 ch32v203f8 ch32v203g6 ch32v203g8 ch32v203k6 ch32v203k8 ch32v203c6 ch32v203c8 ch32v203rb ch32v303cb ch32v303rb ch32v303rc ch32v303vc
// A chip whose pads move by column refuses a table that has no route() of the
// shape st_route() asks for (st/chip.hpp): here its argument is an enum, which
// a column number does not turn into.
#include "ch32vx03/chip.hpp"

enum class Column : uint8_t { first };
struct Table : brio::Ch32vx03Chip {
    template <uint8_t n>
    static bool route(Column) {
        return n != 0u;
    }
};
bool f() { return brio::st_route<Table, 1>(0); }
