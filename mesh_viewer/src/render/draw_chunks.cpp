#include "draw_chunks.hpp"

#include "key_sort.hpp"
#include "parallel/parallel.hpp"

#include <algorithm>
#include <cmath>

namespace mesh_tools::viewer
{

namespace
{

// Where a box is relative to a plane: products of the plane with its nearest and farthest corner, a bit apart
// because of rounding.
std::pair<float, float> range(const Eigen::Vector4f& plane, const Eigen::Vector3f& center, const Eigen::Vector3f& half)
{
    const Eigen::Vector3f n = plane.head<3>();
    const float at_center = n.dot(center) + plane.w();
    const float reach = n.cwiseAbs().dot(half);
    const float rounding = 1e-5f * (n.cwiseAbs().dot(center.cwiseAbs()) + std::abs(plane.w()));
    return {at_center - reach - rounding, at_center + reach + rounding};
}

} // namespace

ChunkCuller::ChunkCuller(const Frustum& eye, const Eigen::Matrix4d& model, float border)
{
    const Eigen::Matrix4f mvp = eye.projection_matrix() * eye.view_matrix() * model.cast<float>();
    const Eigen::Vector4f x = mvp.row(0), y = mvp.row(1), z = mvp.row(2), w = mvp.row(3);
    // The view volume of Vulkan: -w <= x, y <= w and 0 <= z <= w.
    const Eigen::Vector4f side = (1.0f + border) * w;
    m_planes = {side + x, side - x, side + y, side - y, z, w - z};
    m_depth = w;

    const Eigen::Matrix3d axes = model.topLeftCorner<3, 3>();
    const Eigen::Matrix3f linear = axes.cast<float>();
    const Eigen::Vector3f stretch = linear.jacobiSvd().singularValues();
    m_scale = stretch.x();
    m_eye = (axes.inverse() * (eye.eye - model.topRightCorner<3, 1>())).cast<float>();
    m_to_model = model.inverse().cast<float>();
    m_mirrored = !(linear.determinant() > 0.0f);
    m_half = eye.half;
    // The corner of the picture that is farthest from the eye, on the near plane.
    const Eigen::Vector2f corner = eye.center.cwiseAbs() + eye.half;
    m_near = eye.z_near * std::sqrt(1.0f + corner.squaredNorm()) / std::max(stretch.z(), 1e-30f);
}

void ChunkCuller::skip_faded_edges(float min_px, const Eigen::Vector2f& picture_size,
                                   const std::optional<Eigen::Vector3f>& between_eyes)
{
    // edge_fade.glsl: size = 3.4641 * sqrt(area2 / 3.4641) px, gone at min_px / 2. In pixels at eye depth 1
    // a length is `focal` as large.
    const Eigen::Vector2f focal = 0.5f * picture_size.cwiseQuotient(m_half);
    const float min_size = 0.5f * std::max(min_px, 0.0f);
    m_max_area2 = 0.999f * min_size * min_size / (3.4641f * focal.x() * focal.y());
    if (between_eyes)
    {
        m_between_eyes = (m_to_model * between_eyes->homogeneous()).head<3>();
    }
}

void ChunkCuller::skip_back(const Eigen::Vector3f& lo, const Eigen::Vector3f& hi)
{
    const Eigen::Vector3f nearest = m_eye.cwiseMax(lo).cwiseMin(hi);
    // (a mirrored object shows its faces the other way round)
    m_skip_back = !m_mirrored && (nearest - m_eye).norm() > 1.01f * m_near;
}

void ChunkCuller::skip_covered(const Frustum& part, const Eigen::Matrix4d& model)
{
    const Eigen::Matrix4f mvp = part.projection_matrix() * part.view_matrix() * model.cast<float>();
    const Eigen::Vector4f x = mvp.row(0), y = mvp.row(1), w = mvp.row(3);
    m_covered = {w + x, w - x, w + y, w - y};
    m_skip_covered = part.half.minCoeff() > 0.0f;
}

bool ChunkCuller::shows(const DrawChunk& chunk) const
{
    const Eigen::Vector3f center = 0.5f * (chunk.lo + chunk.hi);
    const Eigen::Vector3f half = 0.5f * (chunk.hi - chunk.lo);
    for (const Eigen::Vector4f& plane : m_planes)
    {
        if (range(plane, center, half).second < 0.0f)
        {
            return false;
        }
    }
    if (m_skip_covered && std::all_of(m_covered.begin(), m_covered.end(), [&](const Eigen::Vector4f& plane) {
            return range(plane, center, half).first > 0.0f;
        }))
    {
        return false;
    }

    const Eigen::Vector3f to_eye = m_eye - center;
    const float distance = to_eye.norm(), radius = half.norm();
    if (m_max_area2 > 0.0f && m_between_eyes)
    {
        // At most as large as if it was turned towards the eyes at the nearest place of the box.
        const Eigen::Vector3f nearest = m_between_eyes->cwiseMax(chunk.lo).cwiseMin(chunk.hi);
        if (chunk.max_area2 < m_max_area2 * (nearest - *m_between_eyes).squaredNorm())
        {
            return false;
        }
    }
    else if (m_max_area2 > 0.0f)
    {
        // A triangle's area on the screen is that of its shadow on the plane at eye depth 1:
        // area * (distance of its plane from the eye) / (product of its corners' depths).
        const float depth = m_depth.head<3>().dot(center) + m_depth.w() - m_depth.head<3>().cwiseAbs().dot(half);
        const float area2 = chunk.max_area2 * m_scale * m_scale;
        if (depth > 1e-5f * m_scale * distance &&
            area2 * (distance + radius) * m_scale < m_max_area2 * depth * depth * depth)
        {
            return false;
        }
    }

    if (m_skip_back && chunk.cos_angle > 0.0f && distance > radius)
    {
        // All faces turned away: normal * (eye - point) < 0 for every normal of the cone and every point.
        const float cos_eye = chunk.axis.dot(to_eye) / distance;
        const float sin_eye = std::sqrt(std::max(0.0f, 1.0f - cos_eye * cos_eye));
        const float sin_angle = std::sqrt(std::max(0.0f, 1.0f - chunk.cos_angle * chunk.cos_angle));
        // cos(angle between the eye and the normal of the cone that is closest to it)
        const float closest = cos_eye * chunk.cos_angle + sin_eye * sin_angle;
        if (cos_eye < chunk.cos_angle && closest < -(radius / distance + 1e-3f))
        {
            return false;
        }
    }
    return true;
}

namespace
{

// The lowest 10 bits of v, two zeros between them.
uint32_t spread_bits(uint32_t v)
{
    v = (v | (v << 16)) & 0x030000ffu;
    v = (v | (v << 8)) & 0x0300f00fu;
    v = (v | (v << 4)) & 0x030c30c3u;
    v = (v | (v << 2)) & 0x09249249u;
    return v;
}

} // namespace

std::vector<uint32_t> spatial_order(std::span<const Eigen::Vector3f> points)
{
    const size_t n = points.size();
    Eigen::Vector3f lo = Eigen::Vector3f::Constant(std::numeric_limits<float>::max()), hi = -lo;
    for (const Eigen::Vector3f& p : points)
    {
        lo = lo.cwiseMin(p); // (NaN: ignored)
        hi = hi.cwiseMax(p);
    }
    // The same step in all directions: cubes, whatever the shape of the box.
    const float size = n > 0 ? (hi - lo).maxCoeff() : 0.0f;
    const float cells = size > 0.0f && std::isfinite(size) ? 1023.0f / size : 0.0f;

    std::vector<KeyIndex> entries(n), scratch;
    parallel::for_each_index(n, [&](size_t i) {
        uint32_t key = 0;
        for (int axis = 0; axis < 3; ++axis)
        {
            const float c = (points[i][axis] - lo[axis]) * cells;
            key |= spread_bits(c > 0.0f ? uint32_t(std::min(c, 1023.0f)) : 0u) << axis;
        }
        entries[i] = {key, uint32_t(i)};
    });

    sort_by_key<30, 10>(entries, scratch);
    std::vector<uint32_t> order(n);
    for (size_t i = 0; i < n; ++i)
    {
        order[i] = entries[i].index;
    }
    return order;
}

} // namespace mesh_tools::viewer
