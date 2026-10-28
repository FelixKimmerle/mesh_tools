#pragma once

#include "core/field_values.hpp"

namespace mesh_tools::viewer
{

// Reading values out of data arrays (components, magnitudes, complex parts,
// ranges) is shared with the mesh_proc filters, so it lives there.
using proc::ComplexPart;
using proc::compute_ranges;
using proc::field_range;
using proc::field_value;
using proc::FieldRanges;
using proc::is_complex;
using proc::magnitude_component;
using proc::num_tuples;
using proc::ValueRange;

} // namespace mesh_tools::viewer
