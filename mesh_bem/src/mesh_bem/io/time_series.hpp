#pragma once
// From the frequency domain to time steps.
//
// A time harmonic result stores complex amplitudes u_hat; the physical field is
//     u(t) = Re( u_hat exp(i omega t) ) = Re(u_hat) cos(omega t) - Im(u_hat) sin(omega t).
// time_series() samples one or more periods at `steps_per_period` instants and writes one
// VTU per instant (every complex point / cell field replaced by its real value at that
// time, real fields copied) plus a ParaView collection file (.pvd) listing them with their
// times. Works on any VTU mesh_io reads (surface results, field grids, volume meshes).
// (To move: the time-step field operation into mesh_proc, the output into one Exodus II
// file through mesh_io's TimeSeriesWriter; see docs/mesh_bem_integration.md.)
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

// returns the written file names (the .pvd last)
std::vector<std::string> time_series(const std::string& input, const std::string& output_prefix,
                                     const TimeSeriesOptions& options = {});

} // namespace mesh_tools::bem
