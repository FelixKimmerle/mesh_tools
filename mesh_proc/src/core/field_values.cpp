#include "field_values.hpp"

#include <limits>

#include <cmath>
#include <complex>
#include <type_traits>
#include <variant>

namespace mesh_tools::proc
{

void ValueRange::add(double v)
{
    if (!std::isfinite(v))
    {
        ++non_finite;
        return;
    }
    if (v < min)
    {
        min = v;
    }
    if (v > max)
    {
        max = v;
    }
}

void ValueRange::merge(const ValueRange& other)
{
    if (other.valid())
    {
        add(other.min);
        add(other.max);
    }
    non_finite += other.non_finite;
}

const char* to_string(ComplexPart part)
{
    switch (part)
    {
    case ComplexPart::Magnitude:
        return "Abs";
    case ComplexPart::Real:
        return "Real";
    case ComplexPart::Imaginary:
        return "Imag";
    case ComplexPart::Phase:
        return "Phase";
    }
    return "?";
}

namespace
{

template <typename T> double to_real(const T& v, ComplexPart part)
{
    if constexpr (std::is_same_v<T, std::complex<double>>)
    {
        switch (part)
        {
        case ComplexPart::Real:
            return v.real();
        case ComplexPart::Imaginary:
            return v.imag();
        case ComplexPart::Phase:
            return std::arg(v);
        case ComplexPart::Magnitude:
            break;
        }
        return std::abs(v);
    }
    else
    {
        return static_cast<double>(v);
    }
}

// Calls fn(values, n) with the typed value vector and the component count.
template <typename Fn> auto visit_values(const Field& field, Fn&& fn)
{
    return std::visit([&](const auto& values) { return fn(values, field.num_components); }, field.data);
}

} // namespace

size_t num_tuples(const Field& field)
{
    return visit_values(field, [](const auto& values, size_t n) { return n ? values.size() / n : size_t(0); });
}

bool is_complex(const Field& field)
{
    return std::holds_alternative<std::vector<std::complex<double>>>(field.data);
}

double field_value(const Field& field, size_t tuple, int component, ComplexPart part)
{
    return visit_values(field, [&](const auto& values, size_t n) -> double {
        if (n == 0 || (tuple + 1) * n > values.size() || component >= int(n))
        {
            return std::numeric_limits<double>::quiet_NaN();
        }
        const auto* t = values.data() + tuple * n;
        if (component >= 0)
        {
            return to_real(t[component], part);
        }
        if (n == 1)
        {
            return to_real(t[0], part); // a scalar is its own "magnitude" (keeps the sign)
        }
        double sq = 0.0;
        for (size_t c = 0; c < n; ++c)
        {
            const double v = to_real(t[c], part);
            sq += v * v;
        }
        return std::sqrt(sq);
    });
}

ValueRange field_range(const Field& field, int component, ComplexPart part)
{
    ValueRange r;
    const size_t n = num_tuples(field);
    for (size_t t = 0; t < n; ++t)
    {
        r.add(field_value(field, t, component, part));
    }
    return r;
}

void FieldRanges::merge(const FieldRanges& other)
{
    if (components.size() < other.components.size())
    {
        components.resize(other.components.size());
    }
    for (size_t c = 0; c < other.components.size(); ++c)
    {
        components[c].merge(other.components[c]);
    }
    magnitude.merge(other.magnitude);
}

FieldRanges compute_ranges(const Field& field)
{
    FieldRanges r;
    r.components.resize(field.num_components);
    visit_values(field, [&](const auto& values, size_t n) {
        if (n == 0)
        {
            return 0;
        }
        for (size_t t = 0; (t + 1) * n <= values.size(); ++t)
        {
            double sq = 0.0;
            for (size_t c = 0; c < n; ++c)
            {
                const double v = to_real(values[t * n + c], ComplexPart::Magnitude);
                r.components[c].add(v);
                sq += v * v;
            }
            r.magnitude.add(std::sqrt(sq));
        }
        return 0;
    });
    if (field.num_components == 1)
    {
        r.magnitude = r.components[0];
    }
    return r;
}

Field real_at_phase(const Field& field, double phase)
{
    const auto* values = std::get_if<std::vector<std::complex<double>>>(&field.data);
    if (!values)
    {
        return field;
    }
    const std::complex<double> rotation = std::polar(1.0, phase);
    std::vector<double> real(values->size());
    for (size_t i = 0; i < real.size(); ++i)
    {
        real[i] = ((*values)[i] * rotation).real();
    }
    return {field.name, field.num_components, std::move(real)};
}

void real_at_phase(std::unordered_map<std::string, Field>& fields, double phase)
{
    for (auto& [name, field] : fields)
    {
        field = real_at_phase(field, phase);
    }
}

} // namespace mesh_tools::proc
