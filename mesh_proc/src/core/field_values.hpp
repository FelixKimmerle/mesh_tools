#pragma once

#include "core/mesh_types.hpp"

#include <cstddef>
#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

namespace mesh_tools::proc
{

// Reading values out of data arrays: one real number per tuple (a component,
// the magnitude, or a part of a complex value) and value ranges.

// Range of the finite values seen; NaN / inf are counted separately.
struct ValueRange
{
    double min = std::numeric_limits<double>::infinity();
    double max = -std::numeric_limits<double>::infinity();
    size_t non_finite = 0;

    void add(double v);
    void merge(const ValueRange& other);
    bool valid() const
    {
        return min <= max;
    }
};

// How a complex value becomes a real number (applied per component).
enum class ComplexPart
{
    Magnitude, // |z|
    Real,
    Imaginary,
    Phase, // arg(z) in radians
};
const char* to_string(ComplexPart part);

// Component index meaning "L2 norm over all components" (like ParaView's "Magnitude").
inline constexpr int magnitude_component = -1;

size_t num_tuples(const Field& field);
bool is_complex(const Field& field);

// One real value of tuple `tuple`: a component (0 ... n-1) or the magnitude
// (for single-component fields the value itself).
// Complex values are rotated by exp(i phase) and then reduced with `part`: with ComplexPart::Real
// that is the physical value Re(u_hat exp(i omega t)) of a time-harmonic field at phase omega t.
// Out of range -> NaN.
double field_value(const Field& field, size_t tuple, int component, ComplexPart part = ComplexPart::Magnitude,
                   double phase = 0.0);

// Range of one component (or the magnitude) over all tuples.
ValueRange field_range(const Field& field, int component, ComplexPart part = ComplexPart::Magnitude,
                       double phase = 0.0);

// The range field_value() can take over all phases (for a fixed color range while the phase
// is animated): Real / Imaginary parts of a component in [-max |z|, max |z|], their magnitude
// over components in [0, max |z|_2], Magnitude as field_range(), Phase [-pi, pi]. Real
// fields: field_range().
ValueRange field_range_over_phases(const Field& field, int component, ComplexPart part);

// The exact range of the vector length |Re(z exp(i phase))| (the physical vector of a
// time-harmonic field) over all phases and tuples: per tuple with a = Re z, b = Im z the length
// at phase p is |a cos p - b sin p|, whose extremes over p are the square roots of the
// eigenvalues of [[a.a, a.b], [a.b, b.b]] (an ellipse: max and min at a quarter period apart).
// Tighter than field_range_over_phases() for the magnitude, which gives [0, max |z|_2]: with
// circular polarization the arrows never reach |z|_2. Real fields: field_range() of the magnitude.
ValueRange magnitude_range_over_phases(const Field& field);

// Ranges of every component plus the magnitude (complex values: of |z|).
struct FieldRanges
{
    std::vector<ValueRange> components;
    ValueRange magnitude;

    void merge(const FieldRanges& other);
};
FieldRanges compute_ranges(const Field& field);

// Time-harmonic fields: a complex field holds amplitudes u_hat of u(t) = Re(u_hat exp(i omega t)).
// The physical value at the phase omega t, as float64 with the same components; real fields
// are returned unchanged.
Field real_at_phase(const Field& field, double phase);
// The same for every field of a map, in place.
void real_at_phase(std::unordered_map<std::string, Field>& fields, double phase);

} // namespace mesh_tools::proc
