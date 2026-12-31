// mcu: ch32v006k8 ch32v003f4
// A chip whose pads move by column refuses a table that has no route() of the
// shape st_route() asks for (st/chip.hpp): here its argument is an enum, which
// a column number does not turn into.
#include "ch32v00x/chip.hpp"

enum class Column : uint8_t { first };
struct Table : brio::Ch32v00xChip {
    template <uint8_t n>
    static bool route(Column) {
        return n != 0u;
    }
};
bool f() { return brio::st_route<Table, 1>(0); }
