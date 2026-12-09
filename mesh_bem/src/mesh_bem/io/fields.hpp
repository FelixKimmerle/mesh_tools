#pragma once
// Named data attached to the nodes or cells of a mesh: the result format of every
// solver (functional style: solvers return a Mesh plus Fields, writers take both).
#include <mesh_bem/core/types.hpp>

#include <string>
#include <vector>

namespace mesh_tools::bem
{

struct Field
{
    enum class Location
    {
        Node,
        Cell,
        Global // VTU field data: arrays not attached to nodes or cells (solver state, metadata)
    };
    std::string name;
    Location location = Location::Node;
    int ncomp = 1;
    bool is_complex = false;
    std::vector<double> real;  // size n * ncomp (if !is_complex)
    std::vector<cplx> complex; // size n * ncomp (if is_complex)

    static Field node(std::string n, std::vector<double> v, int nc = 1)
    {
        return {std::move(n), Location::Node, nc, false, std::move(v), {}};
    }
    static Field node(std::string n, std::vector<cplx> v, int nc = 1)
    {
        return {std::move(n), Location::Node, nc, true, {}, std::move(v)};
    }
    static Field cell(std::string n, std::vector<double> v, int nc = 1)
    {
        return {std::move(n), Location::Cell, nc, false, std::move(v), {}};
    }
    static Field cell(std::string n, std::vector<cplx> v, int nc = 1)
    {
        return {std::move(n), Location::Cell, nc, true, {}, std::move(v)};
    }
    static Field global(std::string n, std::vector<double> v, int nc = 1)
    {
        return {std::move(n), Location::Global, nc, false, std::move(v), {}};
    }
    static Field global(std::string n, std::vector<cplx> v, int nc = 1)
    {
        return {std::move(n), Location::Global, nc, true, {}, std::move(v)};
    }
};

using Fields = std::vector<Field>;

// the field with this name and location, or nullptr
inline const Field* find_field(const Fields& fields, const std::string& name, Field::Location location)
{
    for (const auto& f : fields)
    {
        if (f.name == name && f.location == location)
        {
            return &f;
        }
    }
    return nullptr;
}

} // namespace mesh_tools::bem
