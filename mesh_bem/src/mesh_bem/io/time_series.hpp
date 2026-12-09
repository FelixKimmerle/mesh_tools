#pragma once
// From the frequency domain to time steps.
//
// A time harmonic result stores complex amplitudes u_hat; the physical field is
//     u(t) = Re( u_hat exp(i omega t) )        (mesh_proc::real_at_phase)
// time_series() samples one or more periods at `steps_per_period` instants and writes them as
// a time series through mesh_io: one Exodus II file if `output` ends in .exo / .e / .ex2,
// else a ParaView collection output.pvd with output_NNNN.vtu per step. Works on any mesh
// mesh_io reads (surface results, field grids, volume meshes).
#include <string>
#include <vector>

namespace mesh_tools::bem
{

struct TimeSeriesOptions
{
    int steps_per_period = 24;
    int periods = 1;
    double frequency = 0; // 0: take mesh_bem_frequency from the file (else 1 Hz: phase only)
    std::string format = "binary";
};

// returns the written file names (the .pvd / .exo last)
std::vector<std::string> time_series(const std::string& input, const std::string& output,
                                     const TimeSeriesOptions& options = {});

} // namespace mesh_tools::bem
