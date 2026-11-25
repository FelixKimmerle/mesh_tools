#pragma once

#include <vulkan/vulkan.h>

namespace mesh_tools::viewer
{

class VulkanContext;

// One image sampled by fragment shaders, as a descriptor set of its own: a sampler
// (clamp to edge, no mipmaps), a layout with one combined image sampler at binding 0,
// a pool and the set. Bind it as a set of a pipeline made with layout().
class SampledImageSet
{
  public:
    SampledImageSet(const VulkanContext& ctx, VkFilter filter);
    ~SampledImageSet();
    SampledImageSet(const SampledImageSet&) = delete;
    SampledImageSet& operator=(const SampledImageSet&) = delete;

    // Points the set at an image view in SHADER_READ_ONLY_OPTIMAL layout. The set must
    // not be in use by frames in flight.
    void set_image(VkImageView view);

    VkDescriptorSetLayout layout() const
    {
        return m_layout;
    }
    VkDescriptorSet set() const
    {
        return m_set;
    }

  private:
    const VulkanContext& m_ctx;
    VkSampler m_sampler = VK_NULL_HANDLE;
    VkDescriptorSetLayout m_layout = VK_NULL_HANDLE;
    VkDescriptorPool m_pool = VK_NULL_HANDLE;
    VkDescriptorSet m_set = VK_NULL_HANDLE;
};

} // namespace mesh_tools::viewer
