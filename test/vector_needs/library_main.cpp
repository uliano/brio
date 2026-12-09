// test/vector_needs/library_main.cpp - main() for the fixture's builds whose
// driver lives in a library of the program's own (CMakeLists.txt beside this
// file): the bring-up is the library's, this unit calls it.

bool vector_needs_bring_up();

int main() {
    // The answer is not acted on: the guard reads the image, nobody runs it.
    (void)vector_needs_bring_up();
    for (;;) {
    }
}
