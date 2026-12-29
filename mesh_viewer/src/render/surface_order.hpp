#pragma once

#include "key_sort.hpp"
#include "vulkan/buffer.hpp"

#include <Eigen/Dense>
#include <volk.h>

#include <cstdint>
#include <future>
#include <limits>
#include <memory>
#include <span>
#include <vector>

// Transparent surfaces have to be drawn from far to near, so that each one covers what is behind it. The
// triangles of all objects are sorted by their distance from the eye, on the CPU: the GPU draws the same
// triangles as without an order, only from another list. The distance does not change when the viewer
// just looks around, and one order does for both eyes of a headset.
namespace mesh_tools::viewer
{

class FaceGeometry;
class PerCellGeometry;
class VulkanContext;
struct DrawItem;

// The surface of one object.
struct TransparentSurface
{
    std::shared_ptr<const FaceGeometry> faces; // MeshGeometry or PerCellGeometry
    bool gap = false;                          // MeshGeometry: every cell on its own (GpuMesh::draw_surface())
    bool block_colors = false;                 // MeshGeometry: a draw has to know its block
    std::vector<uint8_t> visible_blocks;       // empty: all

    bool operator==(const TransparentSurface&) const = default;
};

// Where everything is.
struct SurfacePose
{
    std::vector<Eigen::Matrix4f> models; // of the objects
    float shrink = 1.0f;                 // of the cells (exploded view)
    Eigen::Vector3f eye = Eigen::Vector3f::Zero();

    bool operator==(const SurfacePose&) const = default;
};

// Indices [first, first + count) are triangles of one block of an object (or of any: TransparentSurface::block_colors).
struct SurfaceDraw
{
    uint32_t object = 0, block = 0;
    uint32_t first = 0, count = 0;
};

// The triangles of some objects, ready to be sorted for one pose after the other. No GPU needed.
class SurfaceSorter
{
  public:
    explicit SurfaceSorter(std::span<const TransparentSurface> surfaces);

    // Far triangles first. The indices are those of GpuMesh::draw_display_surface() (without a gap),
    // GpuMesh::draw_surface() and GpuCells::draw_surface(), with the vertex offsets added.
    //
    // It is exact unless surfaces are closer together than their triangles are large (the triangles'
    // centers are compared), and as long as there are not too many objects or blocks: at most about
    // `max_draws` draws; if they take turns more often than that, thin layers are drawn block by block.
    std::vector<SurfaceDraw> sort(const SurfacePose& pose);
    // Of the last sort().
    const std::vector<uint32_t>& indices() const
    {
        return m_indices;
    }

    static constexpr size_t max_draws = 4096;

  private:
    // What is sorted: triangles, or whole cells (they are convex and do not overlap, so within a cell
    // it is enough to draw the faces on the far side first).
    struct Part // the units of one block of an object
    {
        uint32_t object = 0, block = 0;
        uint32_t first = 0, count = 0; // units
        uint32_t indices_per_unit = 3;
        const PerCellGeometry* cells = nullptr; // units are its cells (in draw order), else triangles
    };
    uint32_t* write_cell(const Part& part, uint32_t place, const Eigen::Vector3f& eye, float shrink,
                         uint32_t* out) const;

    std::vector<TransparentSurface> m_surfaces; // (keeps them alive)
    std::vector<Part> m_parts;
    std::vector<uint32_t> m_part_of;        // per unit
    std::vector<Eigen::Vector3f> m_centers; // per unit
    std::vector<Eigen::Vector3f> m_towards; // per unit, if any object has a gap: what its triangle shrinks to
    std::vector<uint32_t> m_corners;        // per unit 3 indices (cells: unused)
    std::vector<uint32_t> m_indices;
    std::vector<float> m_distance; // (kept for the next time, like the following)
    std::vector<KeyIndex> m_order, m_scratch;
};

// The order for one picture after the other, sorted in the background.
class SurfaceOrder
{
  public:
    explicit SurfaceOrder(const VulkanContext& ctx) : m_ctx(ctx)
    {
    }
    ~SurfaceOrder();
    SurfaceOrder(const SurfaceOrder&) = delete;
    SurfaceOrder& operator=(const SurfaceOrder&) = delete;

    static constexpr double wait = std::numeric_limits<double>::infinity();

    // For a picture of `items` seen from `eye`: exactly once per picture that the GPU gets (it may still be
    // working on the one before). After `max_wait_ms` the picture has to do with the newest order there is;
    // only for other objects than last time it waits until it is ready.
    // `tolerance`: how far the eye may move without sorting again.
    void update(std::span<const DrawItem> items, float shrink, const Eigen::Vector3f& eye, double max_wait_ms = wait,
                float tolerance = 0.0f);

    // Nothing if the surfaces cannot be sorted (out of memory, too many triangles): then draw them as they come.
    std::span<const SurfaceDraw> draws() const
    {
        return m_now.draws;
    }
    // 32 bit indices for draws().
    VkBuffer indices() const
    {
        return m_buffers[m_now.buffer].buffer.handle();
    }
    // The order is the one for the last update(), not for a picture before it: no need to draw again.
    bool up_to_date() const
    {
        return m_up_to_date;
    }

    // The index buffer gets as large as this (12 bytes per triangle).
    static constexpr size_t max_triangles = 16'000'000;

  private:
    struct Order
    {
        std::shared_ptr<SurfaceSorter> sorter;
        SurfacePose pose;
        std::vector<SurfaceDraw> draws;
        size_t buffer = 0; // m_buffers
    };
    struct IndexBuffer
    {
        Buffer buffer;
        uint64_t last_picture = 0; // that uses it
    };
    void start(const SurfacePose& pose);

    const VulkanContext& m_ctx;
    std::vector<TransparentSurface> m_surfaces;
    std::shared_ptr<SurfaceSorter> m_sorter; // of m_surfaces, once there is one
    Order m_now;
    std::vector<IndexBuffer> m_buffers;
    uint64_t m_picture = 1;
    bool m_up_to_date = true;
    bool m_sortable = false;   // m_surfaces
    std::future<Order> m_next; // (last member: its job ends before the rest goes)
};

} // namespace mesh_tools::viewer
