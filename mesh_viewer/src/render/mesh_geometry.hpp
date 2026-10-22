#pragma once

#include "core/render/render_geometry.hpp"

namespace mesh_tools::viewer
{

// The render data of a mesh is built by mesh_proc (no graphics API involved);
// the viewer uploads it as is (GpuMesh, vertex layouts in vertex_formats.hpp).
using MeshGeometry = proc::RenderGeometry;
using BlockRange = proc::BlockRange;
using SurfaceVertex = proc::SurfaceVertex;
using WireVertex = proc::WireVertex;

} // namespace mesh_tools::viewer
