#include "test.hpp"

#include <mesh_bem/io/time_series.hpp>
#include <mesh_bem/io/vtu.hpp>
#include <mesh_bem/mesh/generators.hpp>
#include <mesh_bem/mesh/topology.hpp>

#include <filesystem>

using namespace mesh_tools::bem;

TEST(sphere_geometry)
{
    const Mesh m = gen::icosphere(2.0, 4);
    CHECK_NEAR(total_measure(m), 4 * pi * 4, 0.02 * 16 * pi);
    CHECK_NEAR(enclosed_volume(m, 1), 4.0 / 3 * pi * 8, 0.03 * 4.0 / 3 * pi * 8);
    const auto t = build_topology(m);
    CHECK(t.consistently_oriented);
    CHECK(t.num_components == 1);
    const auto info = component_info(m, t);
    CHECK(info[0].closed && info[0].genus == 0 && info[0].euler == 2);
}

TEST(torus_and_box_topology)
{
    for (bool tri : {true, false})
    {
        const Mesh m = gen::torus(2.0, 0.5, 24, 12, tri);
        const auto t = build_topology(m);
        const auto info = component_info(m, t);
        CHECK(t.consistently_oriented);
        CHECK(info.size() == 1 && info[0].genus == 1);
        CHECK(enclosed_volume(m, 1) > 0);
        CHECK_NEAR(enclosed_volume(m, 1), 2 * pi * pi * 2.0 * 0.25, 0.07 * 2 * pi * pi);
    }
    const Mesh b = gen::box(vec3(0, 0, 0), vec3(1, 2, 3), 2, 3, 4);
    CHECK_NEAR(enclosed_volume(b, 1), 6.0, 1e-12);
    CHECK_NEAR(total_measure(b), 22.0, 1e-12);
    const Mesh cs = gen::cubesphere(1.0, 4, true);
    const auto t = build_topology(cs);
    CHECK(t.consistently_oriented && component_info(cs, t)[0].genus == 0);
}

TEST(incidence_d1_d0_zero)
{
    // curl(grad) = 0: D2 * D1 = 0 on a closed surface
    const Mesh m = gen::torus(2.0, 0.5, 8, 6, false);
    const auto t = build_topology(m);
    const auto d1 = edge_node_incidence(m, t), d2 = cell_edge_incidence(m, t);
    std::vector<std::vector<double>> D1(d1.rows, std::vector<double>(d1.cols));
    for (size_t k = 0; k < d1.val.size(); ++k)
    {
        D1[d1.row[k]][d1.col[k]] += d1.val[k];
    }
    double maxv = 0;
    for (int c = 0; c < d2.rows; ++c)
    {
        std::vector<double> r(d1.cols);
        for (size_t k = 0; k < d2.val.size(); ++k)
        {
            if (d2.row[k] == c)
            {
                for (int j = 0; j < d1.cols; ++j)
                {
                    r[j] += d2.val[k] * D1[d2.col[k]][j];
                }
            }
        }
        for (double v : r)
        {
            maxv = std::max(maxv, std::abs(v));
        }
    }
    CHECK(maxv == 0);
}

TEST(annulus_2d)
{
    const Mesh m = gen::annulus(2.0, 1.0, 64, 32);
    CHECK(m.dim == 2);
    CHECK_NEAR(enclosed_volume(m, 1), pi * 3, 0.01 * 3 * pi);
    CHECK_NEAR(enclosed_volume(m, 2), pi, 0.01 * pi);
    const auto t = build_topology(m);
    CHECK(t.num_components == 2);
}

TEST(vtu_roundtrip)
{
    std::filesystem::create_directories("tmp");
    const Mesh m = gen::cubesphere(1.0, 3, true);
    std::vector<double> nodal(m.num_nodes());
    for (size_t i = 0; i < nodal.size(); ++i)
    {
        nodal[i] = m.nodes[i][0];
    }
    std::vector<cplx> cellc(m.num_cells());
    for (size_t c = 0; c < cellc.size(); ++c)
    {
        cellc[c] = cplx(double(c), -double(c));
    }
    write_mesh("tmp/roundtrip.vtu", m, {Field::node("x", nodal), Field::cell("z", cellc)});
    const Mesh r = read_mesh("tmp/roundtrip.vtu");
    CHECK(r.num_cells() == m.num_cells() && r.num_nodes() == m.num_nodes());
    CHECK_NEAR(total_measure(r), total_measure(m), 1e-12);
    CHECK_NEAR(enclosed_volume(r, 1), enclosed_volume(m, 1), 1e-12);
    const Mesh c2 = gen::circle(1.0, 16);
    write_mesh("tmp/circle.vtu", c2, {}, {.format = "ascii", .compress = false});
    const Mesh r2 = read_mesh("tmp/circle.vtu");
    CHECK(r2.dim == 2 && r2.num_cells() == 16);
}

TEST(time_series_of_complex_fields)
{
    std::filesystem::create_directories("tmp");
    const Mesh m = gen::icosphere(1.0, 1);
    std::vector<cplx> u(m.num_nodes());
    for (size_t i = 0; i < u.size(); ++i)
    {
        u[i] = cplx(m.nodes[i][0], m.nodes[i][1]); // Re = x, Im = y
    }
    write_mesh("tmp/harmonic.vtu", m, {Field::node("u", u), Field::global("mesh_bem_frequency", std::vector<double>{50.0})});
    const auto files = time_series("tmp/harmonic.vtu", "tmp/harmonic_t", {.steps_per_period = 4});
    CHECK(files.size() == 5);
    // t = T/4: Re(u exp(i pi/2)) = -Im(u) = -y
    const auto [mesh, fields] = read_mesh_and_fields(files[1]);
    const Field* f = find_field(fields, "u", Field::Location::Node);
    CHECK(f && !f->is_complex);
    double err = 0;
    for (size_t i = 0; i < mesh.num_nodes(); ++i)
    {
        err = std::max(err, std::abs(f->real[i] + mesh.nodes[i][1]));
    }
    CHECK(err < 1e-12);
}
