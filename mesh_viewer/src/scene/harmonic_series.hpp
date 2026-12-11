#pragma once

// Complex (time-harmonic) fields played as a time series: an in-memory TimeSeriesReader whose
// steps are computed by mesh_proc (proc::harmonic_time_step, u(t) = Re(u_hat exp(i omega t)))
// when the player asks for them. The time-series player (timeline, loop, fps, lock range, the
// step cache) works on it unchanged.

#include "core/mesh_types.hpp"
#include "time_series.hpp"

#include <memory>
#include <vector>

namespace mesh_tools::viewer
{

class HarmonicSeriesReader : public io::TimeSeriesReader
{
  public:
    // One period in `steps` steps. The times are phases in periods (0, 1/steps, ...), whatever the
    // frequency, so animations of different frequencies or step counts line up on the shared
    // timeline; the frequency (<= 0: 1) gives the physical time t = phase / frequency.
    HarmonicSeriesReader(std::shared_ptr<const proc::Mesh64> source, int steps, double frequency);

    const DynamicMesh& mesh() const override
    {
        return m_geometry;
    }
    size_t num_steps() const override
    {
        return m_times.size();
    }
    const std::vector<double>& times() const override
    {
        return m_times;
    }
    TimeStep read_step(size_t step) const override;
    void close() override
    {
    }

    // The mesh with the complex fields (restored when the animation stops).
    const std::shared_ptr<const proc::Mesh64>& source() const
    {
        return m_source;
    }
    double frequency() const
    {
        return m_frequency;
    }

  private:
    std::shared_ptr<const proc::Mesh64> m_source;
    DynamicMesh m_geometry;
    std::vector<double> m_times;
    double m_frequency = 1.0;
};

// True if the mesh has a complex point, cell or field data array.
bool has_complex_fields(const proc::Mesh64& mesh);

// The frequency of a frequency-domain result, from the field data "frequency" or
// "mesh_bem_frequency" (one value); 0 if there is none.
double harmonic_frequency(const proc::Mesh64& mesh);

} // namespace mesh_tools::viewer
