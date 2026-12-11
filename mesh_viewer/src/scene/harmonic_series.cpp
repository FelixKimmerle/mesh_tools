#include "harmonic_series.hpp"

#include "core/field_values.hpp"
#include "core/harmonic.hpp"

namespace mesh_tools::viewer
{

HarmonicSeriesReader::HarmonicSeriesReader(std::shared_ptr<const proc::Mesh64> source, int steps, double frequency)
    : m_source(std::move(source)), m_frequency(frequency > 0 ? frequency : 1.0)
{
    m_geometry = m_source->without_data().to_dynamic();
    for (int k = 0; k < steps; ++k)
    {
        m_times.push_back(double(k) / steps); // the phase, in periods
    }
}

TimeStep HarmonicSeriesReader::read_step(size_t step) const
{
    return proc::harmonic_time_step(*m_source, m_times.at(step) / m_frequency, m_frequency);
}

bool has_complex_fields(const proc::Mesh64& mesh)
{
    auto any = [](const auto& fields) {
        for (const auto& [name, f] : fields)
        {
            if (proc::is_complex(f))
            {
                return true;
            }
        }
        return false;
    };
    if (any(mesh.point_data) || any(mesh.field_data))
    {
        return true;
    }
    for (const auto& b : mesh.cell_blocks)
    {
        if (any(b.cell_data))
        {
            return true;
        }
    }
    return false;
}

double harmonic_frequency(const proc::Mesh64& mesh)
{
    for (const char* name : {"frequency", "mesh_bem_frequency"})
    {
        auto it = mesh.field_data.find(name);
        if (it != mesh.field_data.end() && proc::num_tuples(it->second) == 1 && it->second.num_components == 1)
        {
            const double f = proc::field_value(it->second, 0, 0, proc::ComplexPart::Real);
            if (f > 0)
            {
                return f;
            }
        }
    }
    return 0.0;
}

} // namespace mesh_tools::viewer
