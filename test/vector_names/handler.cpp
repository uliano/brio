// The vector names guard's fixture (CMakeLists.txt beside this file): a
// program of nothing but a function wearing a vector's name, which the build
// gives it. Each form compiles and links - the linker throws the function
// away - and cli/vector_names.py must refuse its image.
//
//   misnamed   extern "C", a name of the family's form no slot of the part's
//              vector table references
//   mangled    a name the table does reference, defined without extern "C"

#if defined(VECTOR_NAMES_MISNAMED)
extern "C" void VECTOR_NAMES_MISNAMED() {}
#else
void VECTOR_NAMES_MANGLED();
void VECTOR_NAMES_MANGLED() {}
#endif

int main() {
    for (;;) {
    }
}
