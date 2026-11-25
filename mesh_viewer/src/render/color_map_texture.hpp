#pragma once

#include "vulkan/image.hpp"
#include "vulkan/sampled_image_set.hpp"

#include <vulkan/vulkan.h>

#include <cstdint>

namespace mesh_tools::viewer
{

class VulkanContext;

// All color map presets baked into one lookup texture for the surface shader:
// row i = preset i, texels [0, lut_size) = the map from t = 0 to 1 (sampled
// linearly), texel lut_size = the NaN color (fetched exactly).
//
// Bound as descriptor set 0, binding 0 (combined image sampler) of the surface pipeline.
class ColorMapTexture
{
  public:
    static constexpr uint32_t lut_size = 256;

    explicit ColorMapTexture(const VulkanContext& ctx);
    ~ColorMapTexture();
    ColorMapTexture(const ColorMapTexture&) = delete;
    ColorMapTexture& operator=(const ColorMapTexture&) = delete;

    VkDescriptorSetLayout set_layout() const
    {
        return m_descriptor.layout();
    }
    VkDescriptorSet set() const
    {
        return m_descriptor.set();
    }

  private:
    void upload();

    const VulkanContext& m_ctx;
    Image m_image;
    SampledImageSet m_descriptor; // linear filtering between neighboring LUT entries (smooth gradients)
};

} // namespace mesh_tools::viewer
