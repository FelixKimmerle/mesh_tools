#include "pipeline.hpp"

#include "context.hpp"
#include "shader.hpp"
#include "vk_check.hpp"

#include <utility>

namespace mesh_tools::viewer
{

namespace
{
constexpr VkShaderStageFlags push_constant_stages = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
}

// =============================================================================
// Pipeline
// =============================================================================

Pipeline::Pipeline(VkDevice device, VkPipeline pipeline, VkPipelineLayout layout)
    : m_device(device), m_pipeline(pipeline), m_layout(layout)
{
}

Pipeline::~Pipeline()
{
    destroy();
}

Pipeline::Pipeline(Pipeline&& other) noexcept
    : m_device(std::exchange(other.m_device, VK_NULL_HANDLE)),
      m_pipeline(std::exchange(other.m_pipeline, VK_NULL_HANDLE)),
      m_layout(std::exchange(other.m_layout, VK_NULL_HANDLE))
{
}

Pipeline& Pipeline::operator=(Pipeline&& other) noexcept
{
    if (this != &other)
    {
        destroy();
        m_device = std::exchange(other.m_device, VK_NULL_HANDLE);
        m_pipeline = std::exchange(other.m_pipeline, VK_NULL_HANDLE);
        m_layout = std::exchange(other.m_layout, VK_NULL_HANDLE);
    }
    return *this;
}

void Pipeline::destroy()
{
    if (m_pipeline)
    {
        vkDestroyPipeline(m_device, m_pipeline, nullptr);
    }
    if (m_layout)
    {
        vkDestroyPipelineLayout(m_device, m_layout, nullptr);
    }
    m_pipeline = VK_NULL_HANDLE;
    m_layout = VK_NULL_HANDLE;
}

void Pipeline::bind(VkCommandBuffer cb) const
{
    vkCmdBindPipeline(cb, VK_PIPELINE_BIND_POINT_GRAPHICS, m_pipeline);
}

void Pipeline::push_constants(VkCommandBuffer cb, const void* data, uint32_t size) const
{
    vkCmdPushConstants(cb, m_layout, push_constant_stages, 0, size, data);
}

// =============================================================================
// PipelineBuilder
// =============================================================================

PipelineBuilder::PipelineBuilder(const VulkanContext& ctx) : m_ctx(ctx)
{
}

PipelineBuilder& PipelineBuilder::shaders(std::filesystem::path vertex_spirv, std::filesystem::path fragment_spirv)
{
    m_vertex_spirv = std::move(vertex_spirv);
    m_fragment_spirv = std::move(fragment_spirv);
    return *this;
}

PipelineBuilder& PipelineBuilder::vertex_input(VertexInputLayout layout)
{
    m_vertex_input = std::move(layout);
    return *this;
}

PipelineBuilder& PipelineBuilder::topology(VkPrimitiveTopology topology)
{
    m_topology = topology;
    return *this;
}

PipelineBuilder& PipelineBuilder::polygon_mode(VkPolygonMode mode)
{
    m_polygon_mode = mode;
    return *this;
}

PipelineBuilder& PipelineBuilder::cull_mode(VkCullModeFlags mode, VkFrontFace front_face)
{
    m_cull_mode = mode;
    m_front_face = front_face;
    return *this;
}

PipelineBuilder& PipelineBuilder::depth(bool test, bool write, VkCompareOp op)
{
    m_depth_test = test;
    m_depth_write = write;
    m_depth_op = op;
    return *this;
}

PipelineBuilder& PipelineBuilder::depth_bias(float constant_factor, float slope_factor)
{
    m_depth_bias = true;
    m_depth_bias_constant = constant_factor;
    m_depth_bias_slope = slope_factor;
    return *this;
}

PipelineBuilder& PipelineBuilder::depth_only()
{
    m_color_write = false;
    return *this;
}

PipelineBuilder& PipelineBuilder::blended_alpha(Alpha rule)
{
    m_alpha = rule;
    return *this;
}

PipelineBuilder& PipelineBuilder::alpha_blending(bool enable)
{
    m_blending = enable;
    return *this;
}

PipelineBuilder& PipelineBuilder::samples(VkSampleCountFlagBits samples)
{
    m_samples = samples;
    return *this;
}

PipelineBuilder& PipelineBuilder::push_constant_size(uint32_t size)
{
    m_push_constant_size = size;
    return *this;
}

PipelineBuilder& PipelineBuilder::descriptor_set_layout(VkDescriptorSetLayout layout)
{
    m_set_layouts.push_back(layout);
    return *this;
}

PipelineBuilder& PipelineBuilder::dynamic_state(VkDynamicState state)
{
    m_dynamic_states.push_back(state);
    return *this;
}

Pipeline PipelineBuilder::build(VkRenderPass render_pass, uint32_t subpass) const
{
    const VkDevice device = m_ctx.device();

    // --- Layout ---
    VkPushConstantRange range{push_constant_stages, 0, m_push_constant_size};
    VkPipelineLayoutCreateInfo layout_info{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    if (m_push_constant_size > 0)
    {
        layout_info.pushConstantRangeCount = 1;
        layout_info.pPushConstantRanges = &range;
    }
    layout_info.setLayoutCount = static_cast<uint32_t>(m_set_layouts.size());
    layout_info.pSetLayouts = m_set_layouts.data();
    VkPipelineLayout layout = VK_NULL_HANDLE;
    VK_CHECK(vkCreatePipelineLayout(device, &layout_info, nullptr, &layout));

    // Wrap early so the layout is released if anything below throws.
    Pipeline result(device, VK_NULL_HANDLE, layout);

    // --- Shaders ---
    const ShaderModule vert(device, m_vertex_spirv);
    const ShaderModule frag(device, m_fragment_spirv);
    VkPipelineShaderStageCreateInfo stages[2]{};
    stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
    stages[0].module = vert.handle();
    stages[0].pName = "main";
    stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
    stages[1].module = frag.handle();
    stages[1].pName = "main";

    // --- Fixed function ---
    VkPipelineVertexInputStateCreateInfo vertex_input{VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
    vertex_input.vertexBindingDescriptionCount = static_cast<uint32_t>(m_vertex_input.bindings.size());
    vertex_input.pVertexBindingDescriptions = m_vertex_input.bindings.data();
    vertex_input.vertexAttributeDescriptionCount = static_cast<uint32_t>(m_vertex_input.attributes.size());
    vertex_input.pVertexAttributeDescriptions = m_vertex_input.attributes.data();

    VkPipelineInputAssemblyStateCreateInfo input_assembly{VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};
    input_assembly.topology = m_topology;

    VkPipelineViewportStateCreateInfo viewport{VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};
    viewport.viewportCount = 1;
    viewport.scissorCount = 1;

    VkPipelineRasterizationStateCreateInfo raster{VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
    raster.polygonMode = m_polygon_mode;
    raster.cullMode = m_cull_mode;
    raster.frontFace = m_front_face;
    raster.lineWidth = 1.0f;
    raster.depthBiasEnable = m_depth_bias ? VK_TRUE : VK_FALSE;
    raster.depthBiasConstantFactor = m_depth_bias_constant;
    raster.depthBiasSlopeFactor = m_depth_bias_slope;

    VkPipelineMultisampleStateCreateInfo multisample{VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};
    multisample.rasterizationSamples = m_samples;

    VkPipelineDepthStencilStateCreateInfo depth{VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO};
    depth.depthTestEnable = m_depth_test ? VK_TRUE : VK_FALSE;
    depth.depthWriteEnable = m_depth_write ? VK_TRUE : VK_FALSE;
    depth.depthCompareOp = m_depth_op;

    VkPipelineColorBlendAttachmentState blend_attachment{};
    blend_attachment.colorWriteMask = m_color_write ? VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                                                          VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT
                                                    : 0;
    if (m_blending)
    {
        blend_attachment.blendEnable = VK_TRUE;
        blend_attachment.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
        blend_attachment.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
        blend_attachment.colorBlendOp = VK_BLEND_OP_ADD;
        blend_attachment.srcAlphaBlendFactor = m_alpha == Alpha::Cover ? VK_BLEND_FACTOR_ONE : VK_BLEND_FACTOR_ZERO;
        blend_attachment.dstAlphaBlendFactor =
            m_alpha == Alpha::Keep    ? VK_BLEND_FACTOR_ONE
            : m_alpha == Alpha::Clear ? VK_BLEND_FACTOR_ZERO
                                      : VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
        blend_attachment.alphaBlendOp = VK_BLEND_OP_ADD;
    }
    VkPipelineColorBlendStateCreateInfo blend{VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
    blend.attachmentCount = 1;
    blend.pAttachments = &blend_attachment;

    VkPipelineDynamicStateCreateInfo dynamic{VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};
    dynamic.dynamicStateCount = static_cast<uint32_t>(m_dynamic_states.size());
    dynamic.pDynamicStates = m_dynamic_states.data();

    VkGraphicsPipelineCreateInfo info{VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO};
    info.stageCount = 2;
    info.pStages = stages;
    info.pVertexInputState = &vertex_input;
    info.pInputAssemblyState = &input_assembly;
    info.pViewportState = &viewport;
    info.pRasterizationState = &raster;
    info.pMultisampleState = &multisample;
    info.pDepthStencilState = &depth;
    info.pColorBlendState = &blend;
    info.pDynamicState = &dynamic;
    info.layout = layout;
    info.renderPass = render_pass;
    info.subpass = subpass;

    VkPipeline pipeline = VK_NULL_HANDLE;
    VK_CHECK(vkCreateGraphicsPipelines(device, m_ctx.pipeline_cache(), 1, &info, nullptr, &pipeline));
    result.m_pipeline = pipeline;
    return result;
}

} // namespace mesh_tools::viewer
