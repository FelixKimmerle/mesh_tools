#include "sampled_image_set.hpp"

#include "context.hpp"
#include "vk_check.hpp"

namespace mesh_tools::viewer
{

SampledImageSet::SampledImageSet(const VulkanContext& ctx, VkFilter filter) : m_ctx(ctx)
{
    const VkDevice device = ctx.device();

    VkSamplerCreateInfo sampler{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    sampler.magFilter = filter;
    sampler.minFilter = filter;
    sampler.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sampler.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sampler.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sampler.maxLod = 0.0f;
    VK_CHECK(vkCreateSampler(device, &sampler, nullptr, &m_sampler));

    VkDescriptorSetLayoutBinding binding{};
    binding.binding = 0;
    binding.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    binding.descriptorCount = 1;
    binding.stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
    VkDescriptorSetLayoutCreateInfo layout{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    layout.bindingCount = 1;
    layout.pBindings = &binding;
    VK_CHECK(vkCreateDescriptorSetLayout(device, &layout, nullptr, &m_layout));

    const VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1};
    VkDescriptorPoolCreateInfo pool{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets = 1;
    pool.poolSizeCount = 1;
    pool.pPoolSizes = &size;
    VK_CHECK(vkCreateDescriptorPool(device, &pool, nullptr, &m_pool));

    VkDescriptorSetAllocateInfo alloc{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    alloc.descriptorPool = m_pool;
    alloc.descriptorSetCount = 1;
    alloc.pSetLayouts = &m_layout;
    VK_CHECK(vkAllocateDescriptorSets(device, &alloc, &m_set));
}

SampledImageSet::~SampledImageSet()
{
    const VkDevice device = m_ctx.device();
    vkDestroyDescriptorPool(device, m_pool, nullptr); // frees m_set
    vkDestroyDescriptorSetLayout(device, m_layout, nullptr);
    vkDestroySampler(device, m_sampler, nullptr);
}

void SampledImageSet::set_image(VkImageView view)
{
    const VkDescriptorImageInfo image{m_sampler, view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    write.dstSet = m_set;
    write.dstBinding = 0;
    write.descriptorCount = 1;
    write.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    write.pImageInfo = &image;
    vkUpdateDescriptorSets(m_ctx.device(), 1, &write, 0, nullptr);
}

} // namespace mesh_tools::viewer
