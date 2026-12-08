#include "mesh_io.hpp"

#include "formats/io_exodus.hpp"
#include "formats/io_gmsh.hpp"
#include "formats/io_obj.hpp"
#include "formats/io_pvd.hpp"
#include "formats/io_stl.hpp"
#include "formats/io_vtk.hpp"
#include "formats/io_vtu.hpp"

#include <mutex>

namespace mesh_tools::io
{

void register_builtin_formats()
{
    static std::once_flag once;
    std::call_once(once, [] {
        vtu::register_format();
        vtk_legacy::register_format();
        exodus::register_format();
        gmsh::register_format();
        stl::register_format();
        obj::register_format();
        pvd::register_format();
    });
}

} // namespace mesh_tools::io
