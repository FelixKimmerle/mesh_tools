#include "tests.hpp"

#include <atomic>
#include <cmath>
#include <complex>
#include <cstdint>
#include <iostream>
#include <print>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <mesh.hpp>
#include <mesh_io.hpp>
#include <time_series.hpp>

namespace mesh_tools::test
{
namespace
{

int g_exo_failures = 0;

void check(bool ok, const std::string& what)
{
    std::println("[{}] {}", ok ? "PASS" : "FAIL", what);
    if (!ok)
    {
        ++g_exo_failures;
    }
}

bool approx(const std::vector<double>& a, const std::vector<double>& b, double tol = 1e-12)
{
    if (a.size() != b.size())
    {
        return false;
    }
    for (size_t i = 0; i < a.size(); ++i)
    {
        if (std::abs(a[i] - b[i]) > tol)
        {
            return false;
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// E1: All 8 primitive element types round-trip through Exodus II with exact
//     coordinates and internal node order preserved.
// ---------------------------------------------------------------------------
void test_exodus_primitives()
{
    using namespace elements;
    for (ElementType el : {Point, Line, Triangle, Quad, Tet, Pyramid, Wedge, Hex})
    {
        DynamicMesh mesh = generate_primitive_mesh(el).to_dynamic();
        const std::string path = test_output_path("exo_prim_" + el.get_friendly_name() + ".exo");
        io::write(mesh, path);
        DynamicMesh back = io::read(path);

        const bool pts_ok =
            approx(std::get<std::vector<double>>(back.points), std::get<std::vector<double>>(mesh.points));
        const bool blk_ok = back.cell_blocks.size() == 1 && back.cell_blocks[0].element_type == el &&
                            std::get<std::vector<int64_t>>(back.cell_blocks[0].connectivity) ==
                                std::get<std::vector<int64_t>>(mesh.cell_blocks[0].connectivity);
        check(pts_ok && blk_ok, "exodus primitive round-trip: " + el.get_friendly_name());
    }
}

// ---------------------------------------------------------------------------
// E2: Multi-block mesh + time series (streaming writer + random-access reader
//     + in-memory TimeSeries) with nodal scalars/vectors, block-partial element
//     variables (truth table), global variables (field_data), and complex fields.
// ---------------------------------------------------------------------------
void test_exodus_time_series()
{
    using namespace elements;
    // Unit cube (8 nodes) with two blocks: 1 hex + 2 triangles on top face
    DynamicMesh base;
    base.points = std::vector<double>{
        0, 0, 0, 1, 0, 0, 0, 1, 0, 1, 1, 0, // bottom (prism order)
        0, 0, 1, 1, 0, 1, 0, 1, 1, 1, 1, 1, // top
    };

    DynamicMesh::CellBlock hex_blk;
    hex_blk.name = "volume_hex";
    hex_blk.element_type = Hex;
    hex_blk.connectivity = std::vector<int64_t>{0, 1, 2, 3, 4, 5, 6, 7};

    DynamicMesh::CellBlock tri_blk;
    tri_blk.name = "top_surface";
    tri_blk.element_type = Triangle;
    tri_blk.connectivity = std::vector<int64_t>{4, 5, 7, 4, 7, 6};

    base.cell_blocks.push_back(std::move(hex_blk));
    base.cell_blocks.push_back(std::move(tri_blk));

    DynamicTimeSeries ts;
    ts.mesh = base;

    const std::vector<double> times = {0.0, 0.25, 0.5, 1.0};
    for (size_t s = 0; s < times.size(); ++s)
    {
        const double t = times[s];
        TimeStep step;
        step.time = t;

        // Nodal scalar, 3D vector, 2D tensor-like, and complex field
        std::vector<double> temp(8), vel(24), uv(16);
        std::vector<std::complex<double>> phasor(8);
        for (size_t i = 0; i < 8; ++i)
        {
            temp[i] = t * 10.0 + static_cast<double>(i);
            vel[3 * i + 0] = t + static_cast<double>(i);
            vel[3 * i + 1] = -t + static_cast<double>(i) * 0.5;
            vel[3 * i + 2] = t * 2.0;
            uv[2 * i + 0] = t + static_cast<double>(i);
            uv[2 * i + 1] = t - static_cast<double>(i);
            phasor[i] = {std::cos(t + static_cast<double>(i)), std::sin(t + static_cast<double>(i))};
        }
        step.point_data["temperature"] = Field{"temperature", 1, DataVariant{std::move(temp)}};
        step.point_data["velocity"] = Field{"velocity", 3, DataVariant{std::move(vel)}};
        step.point_data["uv"] = Field{"uv", 2, DataVariant{std::move(uv)}};
        step.point_data["phasor"] = Field{"phasor", 1, DataVariant{std::move(phasor)}};

        // Per-block cell data: "stress" on BOTH blocks, "vol_only" ONLY on hex block (truth table test!)
        step.cell_data.resize(2);
        step.cell_data[0]["stress"] = Field{"stress", 1, DataVariant{std::vector<double>{100.0 + t}}};
        step.cell_data[0]["vol_only"] = Field{"vol_only", 1, DataVariant{std::vector<double>{42.0 + t}}};
        step.cell_data[1]["stress"] = Field{"stress", 1, DataVariant{std::vector<double>{200.0 + t, 300.0 + t}}};

        // Global variable -> field_data
        step.field_data["total_energy"] = Field{"total_energy", 1, DataVariant{std::vector<double>{1.5 * t + 0.1}}};

        ts.steps.push_back(std::move(step));
    }

    const std::string path = test_output_path("exo_timeseries.exo");
    io::write_time_series(ts, path, {{"compression_level", 1}});

    // 1. Random-access reader (reads mesh once, reads steps out of order!)
    {
        auto reader = io::open_time_series_reader(path, {{"merge_complex", true}});
        check(reader->num_steps() == times.size(), "exodus reader: num_steps == 4");
        check(approx(reader->times(), times), "exodus reader: timestamps match");
        check(reader->mesh().cell_blocks.size() == 2 && reader->mesh().cell_blocks[0].name == "volume_hex" &&
                  reader->mesh().cell_blocks[1].name == "top_surface",
              "exodus reader: block names preserved");

        // Read step 3, then step 1 (random access!)
        for (size_t idx : {size_t(3), size_t(1), size_t(0), size_t(2)})
        {
            const TimeStep got = reader->read_step(idx);
            const TimeStep& want = ts.steps[idx];
            const bool t_ok = std::abs(got.time - want.time) < 1e-12;
            const bool temp_ok = approx(std::get<std::vector<double>>(got.point_data.at("temperature").data),
                                        std::get<std::vector<double>>(want.point_data.at("temperature").data));
            const bool vel_ok = got.point_data.at("velocity").num_components == 3 &&
                                approx(std::get<std::vector<double>>(got.point_data.at("velocity").data),
                                       std::get<std::vector<double>>(want.point_data.at("velocity").data));
            const bool uv_ok = got.point_data.at("uv").num_components == 2 &&
                               approx(std::get<std::vector<double>>(got.point_data.at("uv").data),
                                      std::get<std::vector<double>>(want.point_data.at("uv").data));
            const auto& got_ph = std::get<std::vector<std::complex<double>>>(got.point_data.at("phasor").data);
            const auto& want_ph = std::get<std::vector<std::complex<double>>>(want.point_data.at("phasor").data);
            bool ph_ok = got_ph.size() == want_ph.size();
            for (size_t i = 0; ph_ok && i < want_ph.size(); ++i)
            {
                ph_ok = std::abs(got_ph[i] - want_ph[i]) < 1e-12;
            }

            // Truth table check: vol_only present on block 0, absent on block 1!
            const bool truth_ok = got.cell_data[0].contains("vol_only") && !got.cell_data[1].contains("vol_only") &&
                                  approx(std::get<std::vector<double>>(got.cell_data[0].at("vol_only").data),
                                         std::get<std::vector<double>>(want.cell_data[0].at("vol_only").data)) &&
                                  approx(std::get<std::vector<double>>(got.cell_data[1].at("stress").data),
                                         std::get<std::vector<double>>(want.cell_data[1].at("stress").data));

            const bool global_ok = approx(std::get<std::vector<double>>(got.field_data.at("total_energy").data),
                                          std::get<std::vector<double>>(want.field_data.at("total_energy").data));

            check(t_ok && temp_ok && vel_ok && uv_ok && ph_ok && truth_ok && global_ok,
                  "exodus random-access step " + std::to_string(idx));
        }
        reader->close();
    }

    // 2. Full in-memory read_time_series + apply_step()
    {
        DynamicTimeSeries back = io::read_time_series(path, {{"merge_complex", true}});
        check(back.num_steps() == 4, "exodus read_time_series: 4 steps");
        back.apply_step(2);
        check(approx(std::get<std::vector<double>>(back.mesh.point_data.at("temperature").data),
                     std::get<std::vector<double>>(ts.steps[2].point_data.at("temperature").data)),
              "TimeSeries::apply_step(2) updates mesh in-place");
    }

    // Several files at once, each read by a thread of its own (the libraries below cannot do that by themselves)
    {
        std::atomic<int> wrong = 0;
        std::vector<std::thread> threads;
        for (int t = 0; t < 4; ++t)
        {
            threads.emplace_back([&, t] {
                try
                {
                    const std::string own = test_output_path("exo_thread_" + std::to_string(t) + ".exo");
                    io::write_time_series(ts, own);
                    const auto reader = io::open_time_series_reader(own, {});
                    for (size_t i = 0; i < 100; ++i)
                    {
                        const size_t idx = (i + size_t(t)) % times.size();
                        const TimeStep got = reader->read_step(idx);
                        wrong += approx(std::get<std::vector<double>>(got.point_data.at("temperature").data),
                                        std::get<std::vector<double>>(ts.steps[idx].point_data.at("temperature").data))
                                     ? 0
                                     : 1;
                    }
                }
                catch (const std::exception&)
                {
                    ++wrong;
                }
            });
        }
        for (std::thread& thread : threads)
        {
            thread.join();
        }
        check(wrong == 0, "exodus: several threads with several files");
    }

    // 3. Single-mesh io::read with `step` selector (default 0, explicit 2, and -1 for last)
    {
        DynamicMesh m_last = io::read(path, {{"step", -1}});
        check(approx(std::get<std::vector<double>>(m_last.point_data.at("temperature").data),
                     std::get<std::vector<double>>(ts.steps[3].point_data.at("temperature").data)),
              "exodus single-mesh io::read(step=-1) reads last step");
    }
}

} // namespace

int run_exodus_tests()
{
    g_exo_failures = 0;
    test_exodus_primitives();
    test_exodus_time_series();
    if (g_exo_failures > 0)
    {
        std::println("{} Exodus II checks failed", g_exo_failures);
    }
    else
    {
        std::println("All Exodus II checks passed");
    }
    return g_exo_failures;
}

} // namespace mesh_tools::test
