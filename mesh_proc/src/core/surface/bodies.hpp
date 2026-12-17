#pragma once
// Solid bodies of a closed surface mesh, from the geometry alone (no domain tags).
//
// Every connected component of the surface is a closed, consistently oriented surface. Which
// side is solid follows from nesting: a component enclosed by an even number of other
// components (0, 2, ...) bounds a solid from outside; one enclosed by an odd number bounds a
// cavity of the solid around it. A body is an outer component plus the cavity components
// directly inside it. A component inside a cavity starts a new body (an object in a hollow
// one). Nesting is decided by the generalised winding number of one point of each component
// with respect to the others (exact for closed surfaces that do not intersect).
//
// "Normals out of the solid": positive signed volume for an outer component, negative for a
// cavity component. Components with the opposite orientation are reported (flipped) and
// reversed by orient_solids().
#include "core/mesh_types.hpp"
#include "core/surface/surface_topology.hpp"

#include <vector>

namespace mesh_tools::proc
{

struct SolidBodies
{
    int num_bodies = 0;
    // per surface component (SurfaceTopology::component numbering)
    std::vector<int> body_of_component;
    std::vector<int> depth_of_component;  // number of components enclosing it
    std::vector<int> parent_of_component; // innermost enclosing component, -1 if none
    std::vector<bool> component_flipped;  // normals point into the solid
    std::vector<double> component_volume; // signed volume as oriented in the mesh
    // per body
    std::vector<double> body_volume;  // solid volume: outer minus cavities
    std::vector<int> body_parent;     // body whose cavity contains it, -1 if none
    std::vector<int> outer_component; // its outer boundary component
    // per cell (global numbering over the blocks, as SurfaceTopology::cells)
    std::vector<int> body_of_cell;
};

// Throws unless every component is closed, edge-manifold and consistently oriented
// (triangles / quads).
SolidBodies solid_bodies(const Mesh64& mesh, const SurfaceTopology& t);

// The mesh with every flipped component reversed (normals out of the solids) and the domains
// set: dom_minus = body + 1 on the solid side, dom_plus = 0 (air, including cavities).
Mesh64 orient_solids(const Mesh64& mesh, const SurfaceTopology& t, const SolidBodies& b);

} // namespace mesh_tools::proc
