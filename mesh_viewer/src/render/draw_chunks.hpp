#pragma once

#include "camera.hpp"
#include "face_geometry.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <utility>
#include <vector>

// Leaving out what nobody can see. The triangles / edges / nodes of a mesh are drawn in chunks: about a
// thousand that lie close together, with a box around them. For every picture the CPU decides per chunk
// whether any of it can show (ChunkCuller), so a big mesh costs what is visible of it, not all it has.
//
// Only what does not change the picture is left out:
//   - chunks outside the view
//   - chunks whose edges are all so short on the screen that they are faded out (edge_fade.glsl)
//   - chunks on the back of a closed surface (its front hides them)
//   - chunks where something else covers the picture afterwards
namespace mesh_tools::viewer
{

struct DrawChunk
{
    uint32_t first = 0; // index / vertex of the draw
    uint32_t count = 0;
    uint32_t block = 0;        // cell block, to hide or color it
    int32_t vertex_offset = 0; // added to the indices (DisplaySurface)
    // Box of everything in it and of its cells' centers, so it holds for every gap of the exploded view.
    Eigen::Vector3f lo = Eigen::Vector3f::Constant(std::numeric_limits<float>::max());
    Eigen::Vector3f hi = Eigen::Vector3f::Constant(std::numeric_limits<float>::lowest());
    // Cone of the normals of the faces in it (edges, nodes: of the faces next to them). -1: any direction.
    Eigen::Vector3f axis = Eigen::Vector3f::UnitZ();
    float cos_angle = -1.0f;
    // Edges: twice the area of the largest triangle (edge, center of its cell).
    float max_area2 = 0.0f;

    void extend(const std::array<float, 3>& p)
    {
        const Eigen::Vector3f v(p[0], p[1], p[2]);
        lo = lo.cwiseMin(v);
        hi = hi.cwiseMax(v);
    }
};

// Primitives per chunk: small enough to follow a curved surface, large enough that a few million
// triangles stay a few thousand draws.
inline constexpr uint32_t chunk_size = 1024;

// Decides which chunks of one object show in a picture. Everything is computed in model space.
class ChunkCuller
{
  public:
    // `border`: how much further than the view something may lie, as a fraction of the picture
    // (nodes are as wide as they are, however far their center is outside).
    ChunkCuller(const Frustum& eye, const Eigen::Matrix4d& model, float border = 0.0f);

    // Also leaves out edges that are faded out: elements smaller than `min_px` / 2 in a picture of this
    // size (edge_alpha() in edge_fade.glsl). 0: none. `between_eyes`: in a headset (RoomItems), else from its eye.
    void skip_faded_edges(float min_px, const Eigen::Vector2f& picture_size,
                          const std::optional<Eigen::Vector3f>& between_eyes = {});

    // Also leaves out the back of a closed surface (MeshGeometry::closed) with this box, if the eye is
    // outside of the box: otherwise it may see the surface from inside, or cut into it.
    void skip_back(const Eigen::Vector3f& lo, const Eigen::Vector3f& hi);

    // Also leaves out what lies completely in this part of the view (same eye).
    void skip_covered(const Frustum& part, const Eigen::Matrix4d& model);

    bool shows(const DrawChunk& chunk) const;

    // Draw the near chunks first: what they hide then costs next to nothing. For opaque surfaces.
    void set_near_first(bool on)
    {
        m_near_first = on;
    }
    bool near_first() const
    {
        return m_near_first;
    }
    // From the eye to its box, in model space.
    float distance(const DrawChunk& chunk) const
    {
        return (m_eye.cwiseMax(chunk.lo).cwiseMin(chunk.hi) - m_eye).norm();
    }

  private:
    std::array<Eigen::Vector4f, 6> m_planes;  // a point is inside if all products are >= 0
    std::array<Eigen::Vector4f, 4> m_covered; // the same, of the covered part
    bool m_skip_covered = false;
    Eigen::Vector4f m_depth;                       // times a point: its eye depth
    Eigen::Vector3f m_eye;                         // in model space
    float m_near;                                  // farthest from the eye that the near plane cuts, in model space
    float m_scale;                                 // largest stretch of the model matrix
    Eigen::Vector2f m_half;                        // Frustum::half
    float m_max_area2 = 0.0f;                      // edges: smaller ones are faded out (at depth 1), 0: off
    std::optional<Eigen::Vector3f> m_between_eyes; // in model space
    Eigen::Matrix4f m_to_model;
    bool m_skip_back = false;
    bool m_near_first = false;
    bool m_mirrored = false;
};

// Calls draw(first, count, chunk) for the runs of neighboring chunks that show: of blocks that are not
// hidden, and by `culler` (none: all). `chunk` is any of the run: all have its block and vertex offset.
template <typename Draw>
void draw_visible_chunks(std::span<const DrawChunk> chunks, std::span<const uint8_t> visible_blocks,
                         const std::optional<ChunkCuller>& culler, Draw&& draw)
{
    const DrawChunk* run = nullptr;
    uint32_t end = 0;
    const auto add = [&](const DrawChunk& c) {
        if (run && end == c.first && run->block == c.block && run->vertex_offset == c.vertex_offset)
        {
            end += c.count;
            return;
        }
        if (run)
        {
            draw(run->first, end - run->first, *run);
        }
        run = &c;
        end = c.first + c.count;
    };
    std::vector<std::pair<float, const DrawChunk*>> by_distance;
    for (const DrawChunk& c : chunks)
    {
        if (c.count == 0 || !block_shown(visible_blocks, c.block) || (culler && !culler->shows(c)))
        {
            continue;
        }
        if (culler && culler->near_first())
        {
            by_distance.emplace_back(culler->distance(c), &c);
        }
        else
        {
            add(c);
        }
    }
    std::sort(by_distance.begin(), by_distance.end());
    for (const auto& [distance, chunk] : by_distance)
    {
        add(*chunk);
    }
    if (run)
    {
        draw(run->first, end - run->first, *run);
    }
}

// An order of `points` in which neighbors lie close together (a space-filling curve). Points in the
// same place keep their order.
std::vector<uint32_t> spatial_order(std::span<const Eigen::Vector3f> points);

} // namespace mesh_tools::viewer
