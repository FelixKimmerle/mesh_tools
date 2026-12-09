// Example 6 (advanced): proximity effect between two bus bars
// ============================================================
//
// Physics
//   Two parallel rectangular conductors carry opposite currents (a busbar pair, a
//   two-wire line, the go and return conductor of a winding). The magnetic field of one
//   pushes the current in the other towards the facing sides: the proximity effect adds to
//   the skin effect and increases losses. Relevant for power electronics, transformers,
//   motor windings, high current bus systems. There is no closed form for rectangles: this
//   example shows the field picture and the AC resistance as the gap changes.
//
// PDE and formulation: as in example 5, with three domains (air, bar 1, bar 2), corners
//   included (the current density is singular at convex corners; BEM resolves this on the
//   boundary). Bars driven by +I and -I (no net current: the result is gauge free).
//
// Output: busbars.vtu (boundary values) and busbars_grid.vtu (|J| and A on a grid): open
// busbars_grid.vtu in mesh_viewer, color by J_abs.
#include <mesh_bem/io/vtu.hpp>
#include <mesh_bem/mesh/generators.hpp>
#include <mesh_bem/solver/eddy2d.hpp>

#include <cstdio>

using namespace mesh_tools::bem;

int main()
{
    const double width = 0.01, height = 0.003, sigma = 5.8e7, frequency = 1000.0;
    const int segments_per_mm = 4;
    auto bar = [&](double x_center, int domain) {
        return gen::rectangle(vec3(x_center - width / 2, -height / 2, 0), vec3(x_center + width / 2, height / 2, 0),
                              int(width * 1000 * segments_per_mm), int(height * 1000 * segments_per_mm), domain, 0);
    };
    const double R_dc_pair = 2.0 / (sigma * width * height);
    std::printf("two %g x %g mm copper bars, f = %g Hz, opposite currents\n", width * 1e3, height * 1e3, frequency);
    std::printf("%10s %14s %14s\n", "gap [mm]", "R_ac/R_dc pair", "L [nH/m]");
    for (double gap : {0.002, 0.005, 0.01, 0.03})
    {
        // bars stacked on top of each other (wide faces facing): rotate by swapping axes
        Mesh a = bar(0, 1), b = bar(0, 2);
        for (auto& p : a.nodes)
        {
            p[1] += (height + gap) / 2;
        }
        for (auto& p : b.nodes)
        {
            p[1] -= (height + gap) / 2;
        }
        auto mesh = std::make_shared<Mesh>(merge(a, b));
        Eddy2DConfig config;
        config.frequency = frequency;
        config.conductors = {{.domain = 1, .sigma = sigma, .value = 1.0, .name = "go"},
                             {.domain = 2, .sigma = sigma, .value = -1.0, .name = "return"}};
        const Eddy2DResult result = solve_eddy2d(mesh, config);
        // loop impedance: (V1 - V2) / I
        const cplx Z = result.conductors[0].voltage - result.conductors[1].voltage;
        std::printf("%10.1f %14.4f %14.2f\n", gap * 1e3, Z.real() / R_dc_pair, Z.imag() / (2 * pi * frequency) * 1e9);
        if (gap == 0.002)
        {
            write_mesh("busbars.vtu", *mesh, result.fields);
            // current density on a grid around the bars
            const int n = 120;
            const double x0 = -0.008, x1 = 0.008, y0 = -0.006, y1 = 0.006;
            Mesh grid;
            std::vector<Vec3> points;
            for (int j = 0; j <= n / 2; ++j)
            {
                for (int i = 0; i <= n; ++i)
                {
                    const Vec3 p = vec3(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * j / (n / 2), 0);
                    grid.nodes.push_back(p);
                    points.push_back(p);
                }
            }
            for (int j = 0; j < n / 2; ++j)
            {
                for (int i = 0; i < n; ++i)
                {
                    const int c = j * (n + 1) + i;
                    grid.add_cell(CellType::Quad4, {c, c + 1, c + n + 2, c + n + 1}, 1, 0);
                }
            }
            const FieldSample2D sample = sample_eddy2d(result, mesh, config, points);
            std::vector<double> J_abs(points.size());
            for (size_t i = 0; i < points.size(); ++i)
            {
                J_abs[i] = std::abs(sample.J[i]);
            }
            write_mesh("busbars_grid.vtu", grid,
                       {Field::node("J", sample.J), Field::node("J_abs", J_abs), Field::node("A", sample.A)});
        }
    }
    std::printf("close together the currents crowd on the facing sides (proximity effect); for bars much\n"
                "wider than the gap the 1D estimate t/delta * (sinh 2D + sin 2D)/(cosh 2D - cos 2D), D = t/delta,\n"
                "is approached; far apart each bar tends to its own (isolated) skin effect value.\n");
    return 0;
}
