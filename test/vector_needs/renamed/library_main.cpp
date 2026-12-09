// test/vector_needs/renamed/library_main.cpp - the fixture's driver under a
// name another unit of the same image carries (test/vector_needs/
// CMakeLists.txt, the form `library_renamed`): the family's source, compiled
// into a library of the program's own with no debug information, its object
// `library_main.cpp.obj` beside the program's own library_main.cpp. A guard
// that matched units by their base names would let the program's unit vouch
// for this one.

#include VECTOR_NEEDS_SOURCE
