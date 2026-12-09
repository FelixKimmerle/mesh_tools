#pragma once

// Time-harmonic fields and time series.
//
// A complex field holds the amplitudes of a periodic signal. With one-sided amplitudes
//     u(t) = Re( sum_{k >= 0} u_hat_k exp(i k omega t) ),   omega = 2 pi f,
// a single complex field is the fundamental (k = 1) of a frequency domain result (e.g. an eddy
// current solution): u(t) = Re(u_hat exp(i omega t)).
//
// - harmonic_time_step / harmonic_time_series: complex fields -> real time steps (one or more
//   periods), e.g. to animate a frequency domain result with a time-series player, or to write
//   it as an Exodus II / PVD series.
// - dft / idft: one period of N equally spaced real samples <-> harmonics 0 ... K (K <= N / 2),
//   per field; harmonics_of() does it for every field of a time series. A plain DFT (O(N K) per
//   value), exact up to round-off; idft(dft(x)) == x for K = N / 2.

#include "core/mesh_types.hpp"

#include <time_series.hpp>

#include <span>
#include <vector>

namespace mesh_tools::proc
{

using TimeSeries64 = TimeSeries<int64_t, double>;

// The fields of `mesh` at time t: every complex field u_hat -> Re(u_hat exp(i 2 pi f t))
// (float64, same components); real fields copied. Point, cell and field data.
TimeStep harmonic_time_step(const Mesh64& mesh, double time, double frequency);

// `steps_per_period` x `periods` steps at t_n = n / (steps_per_period f), starting at t = 0
// (the end of the last period is not repeated, so the series loops seamlessly). The mesh of
// the series is the geometry of `mesh` without data. frequency <= 0: 1 (t in periods).
TimeSeries64 harmonic_time_series(const Mesh64& mesh, int steps_per_period, int periods = 1, double frequency = 1.0);

// Harmonics 0 ... num_harmonics of N real samples of one period (all fields of the same size and
// component count; any real type): complex float64 fields named like the first sample,
//     u_hat_0 = 1/N sum_n u_n,
//     u_hat_k = 2/N sum_n u_n exp(-2 pi i k n / N)   (0 < k < N/2),
//     u_hat_{N/2} = 1/N sum_n u_n (-1)^n              (N even),
// so that u_n = Re sum_k u_hat_k exp(2 pi i k n / N). num_harmonics <= N / 2.
std::vector<Field> dft(std::span<const Field> samples, size_t num_harmonics);

// N real samples (float64) of u(t_n) = Re sum_k u_hat_k exp(2 pi i k n / N) from harmonics
// 0 ... K (complex or real fields; real ones count as real amplitudes).
std::vector<Field> idft(std::span<const Field> harmonics, size_t num_samples);

// The harmonics of a time series covering exactly one period with equally spaced steps (the
// end of the period not repeated): the geometry of the series with, for every real field `u`
// that all steps have, the complex fields `u_h0`, `u_h1`, ... `u_h<num_harmonics>` (point,
// cell and field data). `u_h1` is the fundamental: harmonic_time_series() of a mesh holding it
// (renamed to `u`) reproduces the fundamental part of the signal.
Mesh64 harmonics_of(const TimeSeries64& series, size_t num_harmonics);

} // namespace mesh_tools::proc
