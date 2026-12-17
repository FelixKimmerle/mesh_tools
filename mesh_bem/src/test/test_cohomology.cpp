#include "test.hpp"

#include <mesh_bem/mesh/generators.hpp>
#include <mesh_bem/topology/cohomology.hpp>

using namespace mesh_tools::bem;

TEST(linking_number_of_hopf_link)
{
    std::vector<Vec3> a, b;
    for (int i = 0; i < 64; ++i)
    {
        const double t = 2 * pi * i / 64;
        a.push_back(vec3(std::cos(t), std::sin(t), 0));
        b.push_back(vec3(1 + std::cos(t), 0, std::sin(t)));
    }
    CHECK_NEAR(std::abs(linking_number(a, b)), 1.0, 1e-10);
    for (auto& p : b)
    {
        p[0] += 3;
    }
    CHECK_NEAR(linking_number(a, b), 0.0, 1e-10);
}

static void check_surface(const Mesh& m, int genus)
{
    const auto t = build_topology(m);
    const auto s = surface_cohomology(m, t);
    const auto l = classify_loops(m, t, s);
    CHECK(s.genus == genus);
    const size_t ne = t.edges.size();
    // dual cochains: closed and z_i(gen_j) = delta_ij
    for (size_t i = 0; i < s.dual.size(); ++i)
    {
        for (size_t c = 0; c < m.num_cells(); ++c)
        {
            double sum = 0;
            for (int k = 0; k < m.nverts(c); ++k)
            {
                sum += t.cell_edge_sign[c][k] * s.dual[i].value[t.cell_edges[c][k]];
            }
            CHECK(std::abs(sum) < 1e-10);
        }
        for (size_t j = 0; j < s.generators.size(); ++j)
        {
            CHECK_NEAR(period(s.dual[i], loop_chain(s.generators[j], ne)), i == j ? 1.0 : 0.0, 1e-10);
        }
    }
    // current fields: unit period on the matching meridian, zero on longitudes
    for (int a = 0; a < genus; ++a)
    {
        for (int b = 0; b < genus; ++b)
        {
            CHECK_NEAR(period(l.current_fields[a], l.inside_chains[b]), a == b ? 1.0 : 0.0, 1e-10);
            CHECK_NEAR(period(l.current_fields[a], l.outside_chains[b]), 0.0, 1e-10);
        }
    }
}

TEST(cohomology_torus_and_sphere)
{
    check_surface(gen::icosphere(1.0, 2), 0);
    check_surface(gen::torus(2.0, 0.6, 24, 10, true), 1);
    check_surface(gen::torus(2.0, 0.6, 16, 8, false), 1);
    // meridian of a torus around the z axis: it lies in a plane containing the z axis, so
    // the inside-bounding chain must not link the z axis (a vertical line through the hole)
    const Mesh m = gen::torus(2.0, 0.6, 24, 10, true);
    const auto t = build_topology(m);
    const auto s = surface_cohomology(m, t);
    const auto l = classify_loops(m, t, s);
    // build the z axis as a long thin polygon (closed far away)
    std::vector<Vec3> axis = {vec3(0, 0, -50), vec3(0, 0, 50), vec3(100, 0, 50), vec3(100, 0, -50)};
    auto chain_nodes = [&](const std::vector<int>& coeff) {
        // the classified loop is a combination of generators; for genus 1 it is +-1 times one
        // generator or a sum; take the first generator with nonzero coefficient as a proxy
        // when the combination is a single generator
        int nz = 0, which = -1;
        for (size_t j = 0; j < coeff.size(); ++j)
        {
            if (coeff[j])
            {
                ++nz, which = int(j);
            }
        }
        return nz == 1 ? which : -1;
    };
    const int mi = chain_nodes(l.inside_bounding[0]);
    const int lo = chain_nodes(l.outside_bounding[0]);
    if (mi >= 0)
    {
        CHECK_NEAR(linking_number(pushed_loop(m, t, s.generators[mi], 0.0), axis), 0.0, 1e-6);
    }
    if (lo >= 0)
    {
        CHECK_NEAR(std::abs(linking_number(pushed_loop(m, t, s.generators[lo], 0.0), axis)), 1.0, 1e-6);
    }
    // two disjoint tori
    check_surface(merge(gen::torus(2.0, 0.5, 20, 8, true), gen::torus(1.0, 0.3, 16, 8, true, vec3(6, 0, 0))), 2);
}
