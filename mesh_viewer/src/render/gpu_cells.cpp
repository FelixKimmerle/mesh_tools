#include "gpu_cells.hpp"

#include "parallel/parallel.hpp"
#include "vulkan/context.hpp"
#include "vulkan/vk_check.hpp"

#include <algorithm>
#include <array>
#include <format>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace mesh_tools::viewer
{

namespace
{

constexpr uint32_t num_bindings = 7; // positions, connectivity, centers, blocks, tables, scalars, cell ids

// Must match `Block` in shaders/cells.glsl (std430, uints only).
struct GpuBlock
{
    uint32_t first_connectivity = 0;
    uint32_t nodes_per_cell = 0;
    uint32_t first_cell = 0;
    uint32_t first_face = 0;
    uint32_t faces_per_cell = 0;
    uint32_t triangles_per_cell = 0;
    uint32_t edges_per_cell = 0;
    uint32_t table_offset = 0;
    uint32_t scalar_mode = 0;
    uint32_t is_volume = 0;
    uint32_t pad0 = 0, pad1 = 0;
};
static_assert(sizeof(GpuBlock) == 48);

// Table entries (shaders/cells.glsl):
//   triangle: local nodes of its face loop in bits 0-3, 4-7, 8-11, 12-15 (15: no 4th node),
//             bit 16: second triangle of a quad, bits 24-31: local face
//   edge:     local nodes in bits 0-3, 4-7
constexpr uint32_t no_node = 15;

uint32_t triangle_entry(const proc::FaceLoop& f, uint32_t face, uint32_t second)
{
    uint32_t e = 0;
    for (uint32_t k = 0; k < 4; ++k)
    {
        e |= (k < f.num_nodes ? uint32_t(f.nodes[k]) : no_node) << (4 * k);
    }
    return e | (second << 16) | (face << 24);
}

template <typename T> Buffer storage(const VulkanContext& ctx, const std::vector<T>& data)
{
    const VkDeviceSize limit = ctx.properties().limits.maxStorageBufferRange;
    if (data.size() * sizeof(T) > limit)
    {
        throw std::runtime_error(std::format("Exploded view: {} MB exceed the GPU's storage buffer limit of {} MB.",
                                             data.size() * sizeof(T) / 1000000, limit / 1000000));
    }
    if (data.empty())
    {
        const T zero{};
        return Buffer::create_device_local(ctx, &zero, sizeof(T), VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
    }
    return Buffer::create_device_local(ctx, std::span<const T>(data), VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
}

VkDescriptorSetLayout create_layout(const VulkanContext& ctx)
{
    std::array<VkDescriptorSetLayoutBinding, num_bindings> bindings{};
    for (uint32_t i = 0; i < num_bindings; ++i)
    {
        bindings[i].binding = i;
        bindings[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        bindings[i].descriptorCount = 1;
        bindings[i].stageFlags = VK_SHADER_STAGE_VERTEX_BIT;
    }
    VkDescriptorSetLayoutCreateInfo info{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    info.bindingCount = num_bindings;
    info.pBindings = bindings.data();
    VkDescriptorSetLayout layout = VK_NULL_HANDLE;
    VK_CHECK(vkCreateDescriptorSetLayout(ctx.device(), &info, nullptr, &layout));
    return layout;
}

std::pair<VkDescriptorPool, VkDescriptorSet> allocate_single_set(const VulkanContext& ctx,
                                                                 VkDescriptorSetLayout layout)
{
    const VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, num_bindings};
    VkDescriptorPoolCreateInfo pool_info{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool_info.maxSets = 1;
    pool_info.poolSizeCount = 1;
    pool_info.pPoolSizes = &size;
    VkDescriptorPool pool = VK_NULL_HANDLE;
    VK_CHECK(vkCreateDescriptorPool(ctx.device(), &pool_info, nullptr, &pool));

    VkDescriptorSetAllocateInfo alloc{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    alloc.descriptorPool = pool;
    alloc.descriptorSetCount = 1;
    alloc.pSetLayouts = &layout;
    VkDescriptorSet set = VK_NULL_HANDLE;
    VK_CHECK(vkAllocateDescriptorSets(ctx.device(), &alloc, &set));
    return {pool, set};
}

} // namespace

CellSetLayout::CellSetLayout(const VulkanContext& ctx) : m_ctx(ctx), m_layout(create_layout(ctx))
{
}

CellSetLayout::~CellSetLayout()
{
    vkDestroyDescriptorSetLayout(m_ctx.device(), m_layout, nullptr);
}

GpuCells::GpuCells(const VulkanContext& ctx, const PerCellGeometry& g)
    : m_ctx(ctx), m_blocks(g.blocks()), m_chunks(g.chunks())
{
    m_positions = storage(ctx, g.positions());
    std::vector<uint32_t> connectivity(g.connectivity().size());
    std::vector<float> centers(g.centers().size());
    for (const PerCellBlock& b : m_blocks)
    {
        if (!b.drawn)
        {
            continue;
        }
        parallel::for_each_index(b.num_cells, [&](size_t place) {
            const size_t cell = g.draw_order()[b.first_cell + place];
            std::copy_n(g.connectivity().data() + b.first_connectivity + cell * b.nodes_per_cell, b.nodes_per_cell,
                        connectivity.data() + b.first_connectivity + place * b.nodes_per_cell);
            std::copy_n(g.centers().data() + 3 * (b.first_cell + cell), 3, centers.data() + 3 * (b.first_cell + place));
        });
    }
    m_connectivity = storage(ctx, connectivity);
    m_centers = storage(ctx, centers);
    m_cell_ids = storage(ctx, g.draw_order());

    std::vector<uint32_t> tables;
    for (const PerCellBlock& b : m_blocks)
    {
        m_table_offsets.push_back(static_cast<uint32_t>(tables.size()));
        for (uint32_t f = 0; f < b.faces.size(); ++f)
        {
            for (uint32_t t = 0; t + 2 < b.faces[f].num_nodes; ++t)
            {
                tables.push_back(triangle_entry(b.faces[f], f, t));
            }
        }
        for (const auto& e : b.edges)
        {
            tables.push_back(uint32_t(e[0]) | uint32_t(e[1]) << 4);
        }
    }
    m_tables = storage(ctx, tables);
    m_scalars = storage(ctx, std::vector<float>{});
    m_block_info = make_block_info(ScalarMode::None);

    // Identical to CellSetLayout so GpuCells does not depend on ViewportRenderer.
    m_layout = create_layout(ctx);
    std::tie(m_pool, m_set) = allocate_single_set(ctx, m_layout);
    write_descriptors(m_set, m_block_info, m_scalars);
}

GpuCells::~GpuCells()
{
    vkDestroyDescriptorPool(m_ctx.device(), m_pool, nullptr); // frees m_set
    vkDestroyDescriptorSetLayout(m_ctx.device(), m_layout, nullptr);
}

GpuCells::ScalarSet::~ScalarSet()
{
    if (ctx && pool != VK_NULL_HANDLE)
    {
        vkDestroyDescriptorPool(ctx->device(), pool, nullptr);
    }
}

GpuCells::ScalarSet::ScalarSet(ScalarSet&& other) noexcept
    : ctx(other.ctx), block_info(std::move(other.block_info)), scalars(std::move(other.scalars)),
      pool(std::exchange(other.pool, VK_NULL_HANDLE)), set(std::exchange(other.set, VK_NULL_HANDLE))
{
}

GpuCells::ScalarSet& GpuCells::ScalarSet::operator=(ScalarSet&& other) noexcept
{
    if (this != &other)
    {
        if (ctx && pool != VK_NULL_HANDLE)
        {
            vkDestroyDescriptorPool(ctx->device(), pool, nullptr);
        }
        ctx = other.ctx;
        block_info = std::move(other.block_info);
        scalars = std::move(other.scalars);
        pool = std::exchange(other.pool, VK_NULL_HANDLE);
        set = std::exchange(other.set, VK_NULL_HANDLE);
    }
    return *this;
}

Buffer GpuCells::make_block_info(ScalarMode mode) const
{
    std::vector<GpuBlock> info;
    for (size_t i = 0; i < m_blocks.size(); ++i)
    {
        const PerCellBlock& b = m_blocks[i];
        GpuBlock g;
        g.first_connectivity = b.first_connectivity;
        g.nodes_per_cell = b.nodes_per_cell;
        g.first_cell = b.first_cell;
        g.first_face = b.first_face;
        g.faces_per_cell = static_cast<uint32_t>(b.faces.size());
        g.triangles_per_cell = b.triangles_per_cell;
        g.edges_per_cell = static_cast<uint32_t>(b.edges.size());
        g.table_offset = m_table_offsets[i];
        g.scalar_mode = static_cast<uint32_t>(mode);
        g.is_volume = b.dim == 3 ? 1 : 0;
        info.push_back(g);
    }
    return storage(m_ctx, info);
}

void GpuCells::write_descriptors(VkDescriptorSet dst, const Buffer& block_info, const Buffer& scalars) const
{
    const std::array<const Buffer*, num_bindings> buffers = {&m_positions, &m_connectivity, &m_centers, &block_info,
                                                             &m_tables,    &scalars,        &m_cell_ids};
    std::array<VkDescriptorBufferInfo, num_bindings> infos{};
    std::array<VkWriteDescriptorSet, num_bindings> writes{};
    for (uint32_t i = 0; i < num_bindings; ++i)
    {
        infos[i] = {buffers[i]->handle(), 0, VK_WHOLE_SIZE};
        writes[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
        writes[i].dstSet = dst;
        writes[i].dstBinding = i;
        writes[i].descriptorCount = 1;
        writes[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        writes[i].pBufferInfo = &infos[i];
    }
    vkUpdateDescriptorSets(m_ctx.device(), num_bindings, writes.data(), 0, nullptr);
}

GpuCells::ScalarSet GpuCells::create_scalar_set(ScalarMode mode, std::span<const float> values) const
{
    ScalarSet out;
    out.ctx = &m_ctx;
    out.scalars = storage(m_ctx, std::vector<float>(values.begin(), values.end()));
    out.block_info = make_block_info(values.empty() ? ScalarMode::None : mode);
    std::tie(out.pool, out.set) = allocate_single_set(m_ctx, m_layout);
    write_descriptors(out.set, out.block_info, out.scalars);
    return out;
}

void GpuCells::set_scalars(ScalarMode mode, std::span<const float> values)
{
    m_ctx.wait_idle(); // the set and the old buffers may still be used by frames in flight
    m_scalars = storage(m_ctx, std::vector<float>(values.begin(), values.end()));
    m_block_info = make_block_info(values.empty() ? ScalarMode::None : mode);
    write_descriptors(m_set, m_block_info, m_scalars);
}

VkDeviceSize GpuCells::memory_size() const
{
    return m_positions.size() + m_connectivity.size() + m_centers.size() + m_block_info.size() + m_tables.size() +
           m_scalars.size() + m_cell_ids.size();
}

void GpuCells::bind(VkCommandBuffer cb, VkPipelineLayout layout, uint32_t set, VkDescriptorSet override_set) const
{
    const VkDescriptorSet bound_set = override_set != VK_NULL_HANDLE ? override_set : m_set;
    vkCmdBindDescriptorSets(cb, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, set, 1, &bound_set, 0, nullptr);
}

void GpuCells::draw(VkCommandBuffer cb, VkPipelineLayout layout, uint32_t set, Kind kind,
                    std::span<const uint8_t> visible, const std::optional<ChunkCuller>& culler, int only_block,
                    VkDescriptorSet override_set) const
{
    bind(cb, layout, set, override_set);
    draw_visible_chunks(m_chunks, visible, culler, [&](uint32_t first, uint32_t count, const DrawChunk& chunk) {
        if (only_block >= 0 && chunk.block != uint32_t(only_block))
        {
            return;
        }
        const PerCellBlock& block = m_blocks[chunk.block];
        const uint32_t per_cell = kind == Kind::Surface ? 3 * block.triangles_per_cell
                                  : kind == Kind::Edges ? 2 * static_cast<uint32_t>(block.edges.size())
                                                        : block.nodes_per_cell;
        if (per_cell > 0) // (their product: < 2^31, PerCellGeometry checks)
        {
            vkCmdDraw(cb, per_cell * count, 1, per_cell * first, chunk.block); // instance index = block
        }
    });
}

void GpuCells::draw_surface(VkCommandBuffer cb, VkPipelineLayout layout, uint32_t set, std::span<const uint8_t> visible,
                            const std::optional<ChunkCuller>& culler, VkDescriptorSet override_set) const
{
    draw(cb, layout, set, Kind::Surface, visible, culler, -1, override_set);
}

void GpuCells::draw_edges(VkCommandBuffer cb, VkPipelineLayout layout, uint32_t set, std::span<const uint8_t> visible,
                          const std::optional<ChunkCuller>& culler) const
{
    draw(cb, layout, set, Kind::Edges, visible, culler, -1);
}

void GpuCells::draw_nodes(VkCommandBuffer cb, VkPipelineLayout layout, uint32_t set, std::span<const uint8_t> visible,
                          const std::optional<ChunkCuller>& culler) const
{
    draw(cb, layout, set, Kind::Nodes, visible, culler, -1);
}

void GpuCells::draw_block_surface(VkCommandBuffer cb, VkPipelineLayout layout, uint32_t set, uint32_t block) const
{
    draw(cb, layout, set, Kind::Surface, {}, {}, static_cast<int>(block));
}

} // namespace mesh_tools::viewer
