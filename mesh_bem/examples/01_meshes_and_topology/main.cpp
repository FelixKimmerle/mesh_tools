// Example 1 (introductory): boundary meshes, domains and topology
// ===================================================================
//
// What it does
//   Generates the meshes the other examples use, prints what mesh_bem sees in them and writes
//   them as VTU files (open them in mesh_viewer or ParaView):
//     - a sphere (triangles), a "cube sphere" (quads, and a mixed triangle/quad version),
//     - a torus (a ring: genus 1),
//     - 2D curves: a circle and an annulus (a tube cross-section).
//
// Why it matters
//   A boundary element method only meshes the boundaries. Every cell knows the two domains
//   it separates (dom_minus: the side the normal points away from, dom_plus: the side it
//   points into). From this alone mesh_bem knows the subdomains, their volumes (divergence
//   theorem) and, for 3D conductors, their topology: the genus g of a closed surface counts
//   its handles (sphere 0, ring 1). A conductor with g > 0 can carry a current around its
//   hole, which the 3D eddy current solver treats with cohomology (example 8).
//
// The Euler characteristic chi = V - E + F = 2 - 2g of a closed surface is how the genus is
// computed (see mesh_bem/doc/manual, chapter "Meshes and topology").
#include <mesh_bem/io/vtu.hpp>
#include <mesh_bem/mesh/generators.hpp>
#include <mesh_bem/mesh/topology.hpp>
#include <mesh_bem/topology/cohomology.hpp>

#include <cstdio>

using namespace mesh_tools::bem;

static void describe(const char* name, const Mesh& mesh)
{
    const Topology topology = build_topology(mesh);
    const auto components = component_info(mesh, topology);
    std::printf("%-22s %5zu nodes %6zu cells  oriented: %s  ", name, mesh.num_nodes(), mesh.num_cells(),
                topology.consistently_oriented ? "yes" : "NO");
    for (int domain : mesh.domains())
    {
        std::printf(" domain %d: %s %.4f ", domain, mesh.dim == 3 ? "volume" : "area", enclosed_volume(mesh, domain));
    }
    for (const auto& component : components)
    {
        std::printf(" [chi = %d, genus %d]", component.euler, component.genus);
    }
    std::printf("\n");
    write_mesh(std::string(name) + ".vtu", mesh);
}

int main()
{
    describe("sphere", gen::icosphere(1.0, 3));
    describe("cubesphere_quads", gen::cubesphere(1.0, 8));
    describe("cubesphere_mixed", gen::cubesphere(1.0, 8, /*mixed=*/true));
    describe("torus", gen::torus(1.0, 0.3, 40, 12));
    describe("circle_2d", gen::circle(1.0, 64));
    describe("annulus_2d", gen::annulus(1.0, 0.6, 64, 40));

    // the loops around a handle: the meridian (bounds a disk inside the ring: current
    // can flow through it) and the longitude (bounds a disk in the hole: Faraday's law)
    const Mesh ring = gen::torus(1.0, 0.3, 40, 12);
    const Topology ring_topo = build_topology(ring);
    const SurfaceCohomology coh = surface_cohomology(ring, ring_topo);
    const LoopClassification loops = classify_loops(ring, ring_topo, coh);
    std::printf("torus: genus %d, linking matrix of the pushed-off generators:", coh.genus);
    for (const auto& row : loops.linking)
    {
        std::printf(" [%d %d]", row[0], row[1]);
    }
    std::printf("\n  inside-bounding (current loop) = %d * gen0 + %d * gen1\n", loops.inside_bounding[0][0],
                loops.inside_bounding[0][1]);
    std::printf("  outside-bounding (Faraday loop) = %d * gen0 + %d * gen1\n", loops.outside_bounding[0][0],
                loops.outside_bounding[0][1]);
    return 0;
}
