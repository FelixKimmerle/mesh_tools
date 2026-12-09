#include "harmonic.hpp"

#include "field_values.hpp"

#include <cmath>
#include <complex>
#include <numbers>
#include <set>
#include <stdexcept>
#include <string>
#include <variant>

namespace mesh_tools::proc
{

namespace
{

using cplx = std::complex<double>;

// The values of a field as complex numbers (real types: imaginary part 0).
std::vector<cplx> as_complex(const Field& f)
{
    return std::visit(
        [](const auto& v) {
            std::vector<cplx> out;
            out.reserve(v.size());
            for (const auto& x : v)
            {
                if constexpr (std::is_same_v<std::decay_t<decltype(x)>, cplx>)
                {
                    out.push_back(x);
                }
                else
                {
                    out.emplace_back(static_cast<double>(x), 0.0);
                }
            }
            return out;
        },
        f.data);
}

std::vector<double> as_real(const Field& f)
{
    if (is_complex(f))
    {
        throw std::invalid_argument("dft: the samples must be real (field '" + f.name + "')");
    }
    return std::visit(
        [](const auto& v) {
            std::vector<double> out;
            out.reserve(v.size());
            for (const auto& x : v)
            {
                if constexpr (!std::is_same_v<std::decay_t<decltype(x)>, cplx>)
                {
                    out.push_back(static_cast<double>(x));
                }
            }
            return out;
        },
        f.data);
}

Mesh64 geometry_of(const Mesh64& mesh)
{
    Mesh64 g;
    g.points = mesh.points;
    for (const auto& b : mesh.cell_blocks)
    {
        Mesh64::CellBlock nb;
        nb.name = b.name;
        nb.element_type = b.element_type;
        nb.connectivity = b.connectivity;
        g.cell_blocks.push_back(std::move(nb));
    }
    return g;
}

} // namespace

TimeStep harmonic_time_step(const Mesh64& mesh, double time, double frequency)
{
    const double phase = 2 * std::numbers::pi * (frequency > 0 ? frequency : 1.0) * time;
    TimeStep step;
    step.time = time;
    step.point_data = mesh.point_data;
    real_at_phase(step.point_data, phase);
    for (const auto& b : mesh.cell_blocks)
    {
        step.cell_data.push_back(b.cell_data);
        real_at_phase(step.cell_data.back(), phase);
    }
    step.field_data = mesh.field_data;
    real_at_phase(step.field_data, phase);
    return step;
}

TimeSeries64 harmonic_time_series(const Mesh64& mesh, int steps_per_period, int periods, double frequency)
{
    if (steps_per_period < 1 || periods < 1)
    {
        throw std::invalid_argument("harmonic_time_series: steps_per_period and periods must be >= 1");
    }
    const double f = frequency > 0 ? frequency : 1.0;
    TimeSeries64 series;
    series.mesh = geometry_of(mesh);
    for (int n = 0; n < steps_per_period * periods; ++n)
    {
        series.steps.push_back(harmonic_time_step(mesh, double(n) / (steps_per_period * f), f));
    }
    return series;
}

std::vector<Field> dft(std::span<const Field> samples, size_t num_harmonics)
{
    const size_t N = samples.size();
    if (N == 0)
    {
        throw std::invalid_argument("dft: no samples");
    }
    if (num_harmonics > N / 2)
    {
        throw std::invalid_argument("dft: at most N / 2 = " + std::to_string(N / 2) + " harmonics from " +
                                    std::to_string(N) + " samples");
    }
    std::vector<std::vector<double>> x;
    for (const Field& s : samples)
    {
        x.push_back(as_real(s));
        if (x.back().size() != x.front().size() || s.num_components != samples[0].num_components)
        {
            throw std::invalid_argument("dft: the samples of '" + samples[0].name + "' differ in size");
        }
    }
    const size_t m = x.front().size();
    std::vector<Field> out;
    for (size_t k = 0; k <= num_harmonics; ++k)
    {
        const double scale = (k == 0 || 2 * k == N) ? 1.0 / double(N) : 2.0 / double(N);
        std::vector<cplx> h(m, cplx(0.0));
        for (size_t n = 0; n < N; ++n)
        {
            const cplx w = std::polar(scale, -2 * std::numbers::pi * double(k * n % N) / double(N));
            for (size_t i = 0; i < m; ++i)
            {
                h[i] += w * x[n][i];
            }
        }
        out.push_back({samples[0].name, samples[0].num_components, std::move(h)});
    }
    return out;
}

std::vector<Field> idft(std::span<const Field> harmonics, size_t num_samples)
{
    if (harmonics.empty() || num_samples == 0)
    {
        throw std::invalid_argument("idft: no harmonics or no samples");
    }
    std::vector<std::vector<cplx>> h;
    for (const Field& f : harmonics)
    {
        h.push_back(as_complex(f));
        if (h.back().size() != h.front().size())
        {
            throw std::invalid_argument("idft: the harmonics of '" + harmonics[0].name + "' differ in size");
        }
    }
    const size_t m = h.front().size(), N = num_samples;
    std::vector<Field> out;
    for (size_t n = 0; n < N; ++n)
    {
        std::vector<double> u(m, 0.0);
        for (size_t k = 0; k < h.size(); ++k)
        {
            const cplx w = std::polar(1.0, 2 * std::numbers::pi * double(k * n % N) / double(N));
            for (size_t i = 0; i < m; ++i)
            {
                u[i] += (h[k][i] * w).real();
            }
        }
        out.push_back({harmonics[0].name, harmonics[0].num_components, std::move(u)});
    }
    return out;
}

namespace
{
// For every name that is a real field in all maps: its harmonics as <name>_h<k>.
void add_harmonics(const std::vector<const std::unordered_map<std::string, Field>*>& steps, size_t num_harmonics,
                   std::unordered_map<std::string, Field>& out)
{
    if (steps.empty())
    {
        return;
    }
    for (const auto& [name, first] : *steps.front())
    {
        if (is_complex(first))
        {
            continue;
        }
        std::vector<Field> samples;
        for (const auto* s : steps)
        {
            auto it = s->find(name);
            if (it == s->end() || is_complex(it->second))
            {
                samples.clear();
                break;
            }
            samples.push_back(it->second);
        }
        if (samples.empty())
        {
            continue;
        }
        auto h = dft(samples, num_harmonics);
        for (size_t k = 0; k < h.size(); ++k)
        {
            const std::string hname = name + "_h" + std::to_string(k);
            h[k].name = hname;
            out[hname] = std::move(h[k]);
        }
    }
}
} // namespace

Mesh64 harmonics_of(const TimeSeries64& series, size_t num_harmonics)
{
    if (series.steps.empty())
    {
        throw std::invalid_argument("harmonics_of: the series has no steps");
    }
    Mesh64 out = geometry_of(series.mesh);
    std::vector<const std::unordered_map<std::string, Field>*> point, field;
    for (const auto& s : series.steps)
    {
        point.push_back(&s.point_data);
        field.push_back(&s.field_data);
    }
    add_harmonics(point, num_harmonics, out.point_data);
    add_harmonics(field, num_harmonics, out.field_data);
    for (size_t b = 0; b < out.cell_blocks.size(); ++b)
    {
        std::vector<const std::unordered_map<std::string, Field>*> cell;
        for (const auto& s : series.steps)
        {
            if (b < s.cell_data.size())
            {
                cell.push_back(&s.cell_data[b]);
            }
        }
        if (cell.size() == series.steps.size())
        {
            add_harmonics(cell, num_harmonics, out.cell_blocks[b].cell_data);
        }
    }
    return out;
}

} // namespace mesh_tools::proc
