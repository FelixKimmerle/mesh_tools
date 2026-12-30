#pragma once

#include <volk.h>

#include <cstdint>
#include <filesystem>
#include <vector>

namespace mesh_tools::viewer
{

class VulkanContext;

// Vertex buffer layout of a pipeline (bindings + attributes).
struct VertexInputLayout
{
    std::vector<VkVertexInputBindingDescription> bindings;
    std::vector<VkVertexInputAttributeDescription> attributes;
};

// A graphics pipeline together with its layout. Move-only.
class Pipeline
{
  public:
    Pipeline() = default;
    Pipeline(VkDevice device, VkPipeline pipeline, VkPipelineLayout layout);
    ~Pipeline();

    Pipeline(Pipeline&& other) noexcept;
    Pipeline& operator=(Pipeline&& other) noexcept;
    Pipeline(const Pipeline&) = delete;
    Pipeline& operator=(const Pipeline&) = delete;

    void bind(VkCommandBuffer cb) const;

    // Pushes `size` bytes of push constants (visible to vertex + fragment stages).
    void push_constants(VkCommandBuffer cb, const void* data, uint32_t size) const;

    template <typename T> void push_constants(VkCommandBuffer cb, const T& data) const
    {
        push_constants(cb, &data, sizeof(T));
    }

    VkPipeline handle() const
    {
        return m_pipeline;
    }
    VkPipelineLayout layout() const
    {
        return m_layout;
    }
    bool valid() const
    {
        return m_pipeline != VK_NULL_HANDLE;
    }

  private:
    friend class PipelineBuilder;
    void destroy();

    VkDevice m_device = VK_NULL_HANDLE;
    VkPipeline m_pipeline = VK_NULL_HANDLE;
    VkPipelineLayout m_layout = VK_NULL_HANDLE;
};

// Fluent builder for the graphics pipelines of the viewer. Defaults: triangle
// list, filled, no culling, depth test + write (LESS), no blending, dynamic
// viewport / scissor, single sample.
//
//   Pipeline p = PipelineBuilder(ctx)
//                    .shaders(dir / "surface.vert.spv", dir / "surface.frag.spv")
//                    .vertex_input(surface_vertex_layout())
//                    .push_constant_size(sizeof(DrawPushConstants))
//                    .samples(target.samples())
//                    .build(target.render_pass());
class PipelineBuilder
{
  public:
    explicit PipelineBuilder(const VulkanContext& ctx);

    PipelineBuilder& shaders(std::filesystem::path vertex_spirv, std::filesystem::path fragment_spirv);
    PipelineBuilder& vertex_input(VertexInputLayout layout);
    PipelineBuilder& topology(VkPrimitiveTopology topology);
    PipelineBuilder& polygon_mode(VkPolygonMode mode);
    PipelineBuilder& cull_mode(VkCullModeFlags mode, VkFrontFace front_face = VK_FRONT_FACE_COUNTER_CLOCKWISE);
    PipelineBuilder& depth(bool test, bool write, VkCompareOp op = VK_COMPARE_OP_LESS);
    // Pushes geometry slightly back in depth, e.g. so edges drawn on top of faces don't z-fight.
    PipelineBuilder& depth_bias(float constant_factor, float slope_factor);
    PipelineBuilder& alpha_blending(bool enable);
    // What blending does to the alpha that is there already.
    enum class Alpha
    {
        Cover, // what is drawn covers it (premultiplied alpha)
        Keep,  // nothing
        Fade,  // it is less by what covers it
        Clear, // it is 0 wherever something is drawn, however little of that is to be seen
    };
    PipelineBuilder& blended_alpha(Alpha rule);
    PipelineBuilder& depth_only(); // no colors are written
    PipelineBuilder& samples(VkSampleCountFlagBits samples);
    PipelineBuilder& push_constant_size(uint32_t size);
    // Descriptor set layouts, bound as sets 0, 1, ... (e.g. textures sampled by the fragment shader).
    PipelineBuilder& descriptor_set_layout(VkDescriptorSetLayout layout);
    // Additional dynamic states besides viewport and scissor (e.g. VK_DYNAMIC_STATE_LINE_WIDTH).
    PipelineBuilder& dynamic_state(VkDynamicState state);

    Pipeline build(VkRenderPass render_pass, uint32_t subpass = 0) const;

  private:
    const VulkanContext& m_ctx;
    std::filesystem::path m_vertex_spirv;
    std::filesystem::path m_fragment_spirv;
    VertexInputLayout m_vertex_input;
    VkPrimitiveTopology m_topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    VkPolygonMode m_polygon_mode = VK_POLYGON_MODE_FILL;
    VkCullModeFlags m_cull_mode = VK_CULL_MODE_NONE;
    VkFrontFace m_front_face = VK_FRONT_FACE_COUNTER_CLOCKWISE;
    bool m_depth_test = true;
    bool m_depth_write = true;
    VkCompareOp m_depth_op = VK_COMPARE_OP_LESS;
    bool m_depth_bias = false;
    float m_depth_bias_constant = 0.0f;
    float m_depth_bias_slope = 0.0f;
    bool m_blending = false;
    Alpha m_alpha = Alpha::Cover;
    bool m_color_write = true;
    VkSampleCountFlagBits m_samples = VK_SAMPLE_COUNT_1_BIT;
    uint32_t m_push_constant_size = 0;
    std::vector<VkDescriptorSetLayout> m_set_layouts;
    std::vector<VkDynamicState> m_dynamic_states = {VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
};

} // namespace mesh_tools::viewer
