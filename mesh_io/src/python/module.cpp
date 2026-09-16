#include <nanobind/nanobind.h>

#include "../core/test.hpp"


NB_MODULE(mesh_io, m) {
    m.def("add", &add);
}
