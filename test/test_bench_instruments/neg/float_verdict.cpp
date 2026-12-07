// A typed verdict takes an integer: a float would pull the soft-float
// formatter into the images of the cores without an FPU.
// refused: a typed verdict takes an integer
#include "util/testbench.hpp"

struct Sink {
    static bool write_byte(uint8_t) { return true; }
};

void f() {
    brio::TestBench<Sink> bench;
    bench.within("a ratio", 0.5f, 0.25f, 0.75f, "");
}
