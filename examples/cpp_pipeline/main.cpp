// The mesh_tools pipeline in C++: generate a mesh (mesh_proc), check its topology (mesh_proc),
// write and read it (mesh_io), solve an eddy current problem (mesh_bem), write the result as a
// time series (mesh_proc + mesh_io) and look at it in mesh_viewer. A template for own tools:
// copy this directory and add it to nobcpp.cpp like `mesh_tools_example`.
//
//     ./nobcpp release run mesh_tools_example          (writes into the current directory)
//     ./build/nob/release/mesh_viewer ring_t.exo --color J_surface_density    (Space: play)
#include <mesh_io.hpp>
#include <time_series.hpp>

#include "core/generators/surface_generators.hpp"
#include "core/harmonic.hpp"
#include "core/surface/surface_mesh.hpp"
#include "core/surface/surface_topology.hpp"

#include <mesh_bem/io/vtu.hpp>
#include <mesh_bem/mesh/proc_bridge.hpp>
#include <mesh_bem/drivers/eddy3d_hpsi.hpp>

#include <cstdio>

using namespace mesh_tools;

int main()
{
    // 1. a copper ring (torus, R = 10 cm, r = 1 cm): dom_minus = 1 (inside), dom_plus = 0 (air)
    const proc::Mesh64 ring = proc::gen::torus(0.1, 0.01, 48, 12);

    // 2. its topology: one closed component with one hole (genus 1)
    const proc::SurfaceTopology topo = proc::build_surface_topology(ring);
    const auto info = proc::component_info(topo);
    std::printf("ring: %zu points, %zu cells, %d component(s), genus %lld, volume %.4g m^3\n",
                proc::num_points(ring), topo.num_cells(), topo.num_components, (long long)info[0].genus,
                proc::enclosed_volume(ring, 1));

    // 3. through a file, as a mesh from gmsh or any other mesher would come in
    io::write(ring, "ring.vtu");
    const DynamicMesh loaded = io::read("ring.vtu");

    // 4. solve: 50 Hz, a 100 A circular coil of radius 8 cm, 1 cm below the ring
    const bem::Mesh solver_mesh = bem::from_mesh_io(loaded); // the domains come from dom_minus / dom_plus
    bem::EddyScene config;
    config.frequency = 50.0;
    config.conductors = {{.domain = 1, .sigma = 5.8e7, .name = "ring"}};
    config.source_spec.coils = {{.center = bem::vec3(0, 0, -0.01), .axis = bem::vec3(0, 0, 1), .radius = 0.08,
                                 .current = 100.0}};
    const bem::EddySolution result = bem::eddy3d_hpsi(solver_mesh, config);
    std::printf("losses %.4g W, ring current |I| = %.4g A, %d unknowns, %.2f s\n", result.conductors[0].power,
                std::abs(result.loop_currents.at(0)), result.unknowns,
                result.assembly_seconds + result.solve_seconds);

    // 5. results: the complex amplitudes (one VTU, loadable again with load_solution) ...
    bem::save_solution("ring_result.vtu", result, config);
    // ... and one period as 24 real time steps in one Exodus II file
    const proc::Mesh64 amplitudes = bem::to_mesh_io(*result.surface, result.fields).cast<int64_t, double>();
    const proc::TimeSeries64 series = proc::harmonic_time_series(amplitudes, 24, 1, config.frequency);
    io::write_time_series(series, "ring_t.exo");
    std::printf("wrote ring.vtu, ring_result.vtu, ring_t.exo\n");
    return 0;
}
