#include "gradient.hpp"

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

// One real value per point: the selected component or the magnitude (complex: of |z|).
std::vector<double> point_scalars(const Field& field, size_t num_points, int component)
{
    if (component >= static_cast<int>(field.num_components))
    {
        throw std::runtime_error("Gradient: component " + std::to_string(component) + " of '" + field.name +
                                 "' does not exist.");
    }
    std::vector<double> out(num_points);
    parallel::for_each_index(num_points, [&](size_t i) { out[i] = field_value(field, i, component); });
    return out;
}

Eigen::Vector3d cell_gradient(const Mesh64& mesh, std::span<const int64_t> nodes, const std::vector<double>& f)
{
    const Eigen::Vector3d nan = Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
    const Eigen::Index n = static_cast<Eigen::Index>(nodes.size());
    if (n < 2)
    {
        return nan;
    }
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    double f_mean = 0.0;
    for (int64_t node : nodes)
    {
        center += point(mesh, node);
        f_mean += f[node];
    }
    center /= double(n);
    f_mean /= double(n);
    if (!std::isfinite(f_mean))
    {
        return nan;
    }

    using MaxA = Eigen::Matrix<double, Eigen::Dynamic, 3, 0, 8, 3>;
    using MaxB = Eigen::Matrix<double, Eigen::Dynamic, 1, 0, 8, 1>;
    if (n <= 8)
    {
        MaxA a(n, 3);
        MaxB b(n);
        for (Eigen::Index k = 0; k < n; ++k)
        {
            a.row(k) = (point(mesh, nodes[k]) - center).transpose();
            b(k) = f[nodes[k]] - f_mean;
        }
        const double scale = a.cwiseAbs().maxCoeff();
        if (!(scale > 0.0))
        {
            return nan;
        }
        Eigen::CompleteOrthogonalDecomposition<MaxA> cod(a / scale);
        cod.setThreshold(1e-8);
        return cod.solve(b) / scale;
    }

    Eigen::MatrixX3d a(n, 3);
    Eigen::VectorXd b(n);
    for (Eigen::Index k = 0; k < n; ++k)
    {
        a.row(k) = (point(mesh, nodes[k]) - center).transpose();
        b(k) = f[nodes[k]] - f_mean;
    }
    // Scale for a well conditioned rank decision on small / large cells.
    const double scale = a.cwiseAbs().maxCoeff();
    if (!(scale > 0.0))
    {
        return nan;
    }
    Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixX3d> cod(a / scale);
    cod.setThreshold(1e-8);
    return cod.solve(b) / scale;
}

} // namespace

std::string add_gradient(Mesh64& mesh, const GradientOptions& options, const ProgressFn& progress)
{
    const auto it = mesh.point_data.find(options.field);
    if (it == mesh.point_data.end())
    {
        throw std::runtime_error("Gradient: point data array '" + options.field + "' not found.");
    }
    const size_t np = num_points(mesh);
    const std::vector<double> f = point_scalars(it->second, np, options.component);
    const std::string name = options.output_name.empty() ? "grad(" + options.field + ")" : options.output_name;

    // Cell gradients of every block.
    std::vector<std::vector<double>> cell_grads(mesh.cell_blocks.size());
    for (size_t b = 0; b < mesh.cell_blocks.size(); ++b)
    {
        report(progress, "Cell gradients", 0.8f * float(b) / float(mesh.cell_blocks.size()));
        const auto& block = mesh.cell_blocks[b];
        const size_t nc = num_cells(block);
        cell_grads[b].resize(3 * nc);
        parallel::for_each_index(nc, [&](size_t c) {
            const Eigen::Vector3d g = cell_gradient(mesh, cell_nodes(block, c), f);
            for (int k = 0; k < 3; ++k)
            {
                cell_grads[b][3 * c + k] = g[k];
            }
        });
    }

    if (options.output == FieldLocation::Cell)
    {
        for (size_t b = 0; b < mesh.cell_blocks.size(); ++b)
        {
            mesh.cell_blocks[b].cell_data[name] = Field{name, 3, DataVariant{std::move(cell_grads[b])}};
        }
    }
    else
    {
        // Average of the finite cell gradients around each node.
        report(progress, "Averaging to points", 0.85f);
        std::vector<double> sum(3 * np, 0.0);
        std::vector<uint32_t> count(np, 0);
        for (size_t b = 0; b < mesh.cell_blocks.size(); ++b)
        {
            const auto& block = mesh.cell_blocks[b];
            for (size_t c = 0; c < num_cells(block); ++c)
            {
                const double* g = &cell_grads[b][3 * c];
                if (!std::isfinite(g[0]) || !std::isfinite(g[1]) || !std::isfinite(g[2]))
                {
                    continue;
                }
                for (int64_t node : cell_nodes(block, c))
                {
                    for (int k = 0; k < 3; ++k)
                    {
                        sum[3 * node + k] += g[k];
                    }
                    ++count[node];
                }
            }
        }
        for (size_t p = 0; p < np; ++p)
        {
            for (int k = 0; k < 3; ++k)
            {
                sum[3 * p + k] = count[p] > 0 ? sum[3 * p + k] / count[p] : std::numeric_limits<double>::quiet_NaN();
            }
        }
        mesh.point_data[name] = Field{name, 3, DataVariant{std::move(sum)}};
    }
    report(progress, "Done", 1.0f);
    return name;
}

} // namespace mesh_tools::proc
