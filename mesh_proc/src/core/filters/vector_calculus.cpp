#include "vector_calculus.hpp"

#include "core/cell_geometry.hpp"
#include "core/field_values.hpp"
#include "parallel/parallel.hpp"

#include <Eigen/Dense>

#include <cmath>
#include <limits>
#include <stdexcept>

namespace mesh_tools::proc
{

namespace
{

// Extract 3-component real vectors per point (complex: Re(u exp(i phase))).
std::vector<Eigen::Vector3d> point_vectors(const Field& field, size_t num_points, double phase, int min_comp)
{
    if (static_cast<int>(field.num_components) < min_comp || field.num_components > 3)
    {
        throw std::runtime_error("'" + field.name + "' has " + std::to_string(field.num_components) +
                                 " components (expected " + std::to_string(min_comp) + "..3).");
    }
    std::vector<Eigen::Vector3d> out(num_points);
    parallel::for_each_index(num_points, [&](size_t i) {
        const double vx = field_value(field, i, 0, ComplexPart::Real, phase);
        const double vy = field_value(field, i, 1, ComplexPart::Real, phase);
        const double vz = field.num_components > 2 ? field_value(field, i, 2, ComplexPart::Real, phase) : 0.0;
        out[i] = Eigen::Vector3d(vx, vy, vz);
    });
    return out;
}

// Least-squares Jacobian J(r, c) = d F_c / d x_r (rows = spatial x,y,z; cols = vector components).
Eigen::Matrix3d cell_jacobian(const Mesh64& mesh, std::span<const int64_t> nodes,
                              const std::vector<Eigen::Vector3d>& v)
{
    const Eigen::Matrix3d nan = Eigen::Matrix3d::Constant(std::numeric_limits<double>::quiet_NaN());
    const Eigen::Index n = static_cast<Eigen::Index>(nodes.size());
    if (n < 2)
    {
        return nan;
    }
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    Eigen::Vector3d v_mean = Eigen::Vector3d::Zero();
    for (int64_t node : nodes)
    {
        center += point(mesh, node);
        v_mean += v[node];
    }
    center /= double(n);
    v_mean /= double(n);
    if (!v_mean.allFinite())
    {
        return nan;
    }

    auto solve = [&](auto& a, auto& b) -> Eigen::Matrix3d {
        for (Eigen::Index k = 0; k < n; ++k)
        {
            a.row(k) = (point(mesh, nodes[k]) - center).transpose();
            b.row(k) = (v[nodes[k]] - v_mean).transpose();
        }
        const double scale = a.cwiseAbs().maxCoeff();
        if (!(scale > 0.0))
        {
            return nan;
        }
        Eigen::CompleteOrthogonalDecomposition<std::decay_t<decltype(a)>> cod(a / scale);
        cod.setThreshold(1e-8);
        return cod.solve(b) / scale;
    };

    if (n <= 8)
    {
        Eigen::Matrix<double, Eigen::Dynamic, 3, 0, 8, 3> a(n, 3), b(n, 3);
        return solve(a, b);
    }
    Eigen::MatrixX3d a(n, 3), b(n, 3);
    return solve(a, b);
}

void store_cell_or_point(Mesh64& mesh, const std::string& name, size_t ncomp, FieldLocation loc,
                         std::vector<std::vector<double>>& cell_values, const ProgressFn& progress)
{
    if (loc == FieldLocation::Cell)
    {
        for (size_t b = 0; b < mesh.cell_blocks.size(); ++b)
        {
            mesh.cell_blocks[b].cell_data[name] = Field{name, ncomp, DataVariant{std::move(cell_values[b])}};
        }
        return;
    }
    report(progress, "Averaging to points", 0.85f);
    const size_t np = num_points(mesh);
    std::vector<double> sum(ncomp * np, 0.0);
    std::vector<uint32_t> count(np, 0);
    for (size_t b = 0; b < mesh.cell_blocks.size(); ++b)
    {
        const auto& block = mesh.cell_blocks[b];
        for (size_t c = 0; c < num_cells(block); ++c)
        {
            const double* val = &cell_values[b][ncomp * c];
            bool ok = true;
            for (size_t k = 0; k < ncomp; ++k)
            {
                ok &= std::isfinite(val[k]);
            }
            if (!ok)
            {
                continue;
            }
            for (int64_t node : cell_nodes(block, c))
            {
                for (size_t k = 0; k < ncomp; ++k)
                {
                    sum[ncomp * node + k] += val[k];
                }
                ++count[node];
            }
        }
    }
    for (size_t p = 0; p < np; ++p)
    {
        for (size_t k = 0; k < ncomp; ++k)
        {
            sum[ncomp * p + k] = count[p] > 0 ? sum[ncomp * p + k] / count[p] : std::numeric_limits<double>::quiet_NaN();
        }
    }
    mesh.point_data[name] = Field{name, ncomp, DataVariant{std::move(sum)}};
}

} // namespace

std::string add_curl(Mesh64& mesh, const VectorCalculusOptions& options, const ProgressFn& progress)
{
    const auto it = mesh.point_data.find(options.field);
    if (it == mesh.point_data.end())
    {
        throw std::runtime_error("Curl: point data array '" + options.field + "' not found.");
    }
    const auto v = point_vectors(it->second, num_points(mesh), options.phase, 3);
    const std::string name = options.output_name.empty() ? "curl(" + options.field + ")" : options.output_name;

    std::vector<std::vector<double>> cell_curl(mesh.cell_blocks.size());
    for (size_t b = 0; b < mesh.cell_blocks.size(); ++b)
    {
        report(progress, "Cell curl", 0.8f * float(b) / float(std::max<size_t>(1, mesh.cell_blocks.size())));
        const auto& block = mesh.cell_blocks[b];
        const size_t nc = num_cells(block);
        cell_curl[b].resize(3 * nc);
        parallel::for_each_index(nc, [&](size_t c) {
            const Eigen::Matrix3d J = cell_jacobian(mesh, cell_nodes(block, c), v);
            // J(r, col) = d F_col / d x_r
            cell_curl[b][3 * c + 0] = J(1, 2) - J(2, 1); // dFz/dy - dFy/dz
            cell_curl[b][3 * c + 1] = J(2, 0) - J(0, 2); // dFx/dz - dFz/dx
            cell_curl[b][3 * c + 2] = J(0, 1) - J(1, 0); // dFy/dx - dFx/dy
        });
    }
    store_cell_or_point(mesh, name, 3, options.output, cell_curl, progress);
    report(progress, "Done", 1.0f);
    return name;
}

std::string add_divergence(Mesh64& mesh, const VectorCalculusOptions& options, const ProgressFn& progress)
{
    const auto it = mesh.point_data.find(options.field);
    if (it == mesh.point_data.end())
    {
        throw std::runtime_error("Divergence: point data array '" + options.field + "' not found.");
    }
    const auto v = point_vectors(it->second, num_points(mesh), options.phase, 2);
    const std::string name = options.output_name.empty() ? "div(" + options.field + ")" : options.output_name;

    std::vector<std::vector<double>> cell_div(mesh.cell_blocks.size());
    for (size_t b = 0; b < mesh.cell_blocks.size(); ++b)
    {
        report(progress, "Cell divergence", 0.8f * float(b) / float(std::max<size_t>(1, mesh.cell_blocks.size())));
        const auto& block = mesh.cell_blocks[b];
        const size_t nc = num_cells(block);
        cell_div[b].resize(nc);
        parallel::for_each_index(nc, [&](size_t c) {
            const Eigen::Matrix3d J = cell_jacobian(mesh, cell_nodes(block, c), v);
            cell_div[b][c] = J(0, 0) + J(1, 1) + J(2, 2);
        });
    }
    store_cell_or_point(mesh, name, 1, options.output, cell_div, progress);
    report(progress, "Done", 1.0f);
    return name;
}

std::string add_magnitude(Mesh64& mesh, const MagnitudeOptions& options, const ProgressFn& progress)
{
    const std::string name = options.output_name.empty() ? "|" + options.field + "|" : options.output_name;
    if (options.location == FieldLocation::Point)
    {
        const auto it = mesh.point_data.find(options.field);
        if (it == mesh.point_data.end())
        {
            throw std::runtime_error("Magnitude: point data array '" + options.field + "' not found.");
        }
        const size_t np = num_points(mesh);
        std::vector<double> out(np);
        parallel::for_each_index(np, [&](size_t i) {
            out[i] = field_value(it->second, i, magnitude_component, ComplexPart::Magnitude);
        });
        mesh.point_data[name] = Field{name, 1, DataVariant{std::move(out)}};
    }
    else
    {
        bool found = false;
        for (auto& block : mesh.cell_blocks)
        {
            const auto it = block.cell_data.find(options.field);
            if (it == block.cell_data.end())
            {
                continue;
            }
            found = true;
            const size_t nc = num_cells(block);
            std::vector<double> out(nc);
            parallel::for_each_index(nc, [&](size_t c) {
                out[c] = field_value(it->second, c, magnitude_component, ComplexPart::Magnitude);
            });
            block.cell_data[name] = Field{name, 1, DataVariant{std::move(out)}};
        }
        if (!found)
        {
            throw std::runtime_error("Magnitude: cell data array '" + options.field + "' not found.");
        }
    }
    report(progress, "Done", 1.0f);
    return name;
}

std::string add_cell_to_point(Mesh64& mesh, const FieldConvertOptions& options, const ProgressFn& progress)
{
    size_t ncomp = 0;
    for (const auto& block : mesh.cell_blocks)
    {
        if (const auto it = block.cell_data.find(options.field); it != block.cell_data.end())
        {
            ncomp = it->second.num_components;
            break;
        }
    }
    if (ncomp == 0)
    {
        throw std::runtime_error("Cell to Point: cell data array '" + options.field + "' not found.");
    }
    const std::string name = options.output_name.empty() ? options.field : options.output_name;
    const size_t np = num_points(mesh);
    std::vector<double> sum(ncomp * np, 0.0);
    std::vector<uint32_t> count(np, 0);
    for (const auto& block : mesh.cell_blocks)
    {
        const auto it = block.cell_data.find(options.field);
        if (it == block.cell_data.end() || it->second.num_components != ncomp)
        {
            continue;
        }
        const Field& f = it->second;
        for (size_t c = 0; c < num_cells(block); ++c)
        {
            std::vector<double> vals(ncomp);
            bool ok = true;
            for (size_t k = 0; k < ncomp; ++k)
            {
                vals[k] = field_value(f, c, int(k), ComplexPart::Real);
                ok &= std::isfinite(vals[k]);
            }
            if (!ok)
            {
                continue;
            }
            for (int64_t node : cell_nodes(block, c))
            {
                for (size_t k = 0; k < ncomp; ++k)
                {
                    sum[ncomp * node + k] += vals[k];
                }
                ++count[node];
            }
        }
    }
    for (size_t p = 0; p < np; ++p)
    {
        for (size_t k = 0; k < ncomp; ++k)
        {
            sum[ncomp * p + k] = count[p] > 0 ? sum[ncomp * p + k] / count[p] : std::numeric_limits<double>::quiet_NaN();
        }
    }
    mesh.point_data[name] = Field{name, ncomp, DataVariant{std::move(sum)}};
    report(progress, "Done", 1.0f);
    return name;
}

std::string add_point_to_cell(Mesh64& mesh, const FieldConvertOptions& options, const ProgressFn& progress)
{
    const auto it = mesh.point_data.find(options.field);
    if (it == mesh.point_data.end())
    {
        throw std::runtime_error("Point to Cell: point data array '" + options.field + "' not found.");
    }
    const Field& f = it->second;
    const size_t ncomp = f.num_components;
    const std::string name = options.output_name.empty() ? options.field : options.output_name;
    for (auto& block : mesh.cell_blocks)
    {
        const size_t nc = num_cells(block);
        std::vector<double> out(ncomp * nc, 0.0);
        parallel::for_each_index(nc, [&](size_t c) {
            const auto nodes = cell_nodes(block, c);
            if (nodes.empty())
            {
                return;
            }
            for (size_t k = 0; k < ncomp; ++k)
            {
                double s = 0.0;
                for (int64_t node : nodes)
                {
                    s += field_value(f, size_t(node), int(k), ComplexPart::Real);
                }
                out[ncomp * c + k] = s / double(nodes.size());
            }
        });
        block.cell_data[name] = Field{name, ncomp, DataVariant{std::move(out)}};
    }
    report(progress, "Done", 1.0f);
    return name;
}

void warp_by_vector(Mesh64& mesh, const WarpOptions& options, const ProgressFn& progress)
{
    const auto it = mesh.point_data.find(options.field);
    if (it == mesh.point_data.end())
    {
        throw std::runtime_error("Warp by Vector: point data array '" + options.field + "' not found.");
    }
    const size_t np = num_points(mesh);
    const auto v = point_vectors(it->second, np, options.phase, 2);
    parallel::for_each_index(np, [&](size_t p) {
        if (v[p].allFinite())
        {
            mesh.points[3 * p + 0] += options.scale * v[p].x();
            mesh.points[3 * p + 1] += options.scale * v[p].y();
            mesh.points[3 * p + 2] += options.scale * v[p].z();
        }
    });
    report(progress, "Done", 1.0f);
}

} // namespace mesh_tools::proc
