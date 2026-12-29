#pragma once

#include "buffer.hpp"
#include "image.hpp"

#include <imgui.h>

#include <array>
#include <cstdint>
#include <span>

namespace mesh_tools::viewer
{

class VulkanContext;

// An image that changes often (camera pictures), shown through ImGui. Belongs to the ImGui context
// that is current when it first gets pixels.
class StreamingTexture
{
  public:
    explicit StreamingTexture(const VulkanContext& ctx) : m_ctx(ctx)
    {
    }
    ~StreamingTexture();
    StreamingTexture(const StreamingTexture&) = delete;
    StreamingTexture& operator=(const StreamingTexture&) = delete;

    // The next picture: RGB, rows top to bottom. At most once per frame.
    void set_pixels(uint32_t width, uint32_t height, std::span<const uint8_t> rgb);
    // Copies it to the GPU. In every frame, outside of a render pass, before the texture is drawn.
    void record(VkCommandBuffer cb);

    bool valid() const
    {
        return m_texture != VK_NULL_HANDLE;
    }
    ImTextureID texture_id() const
    {
        return reinterpret_cast<ImTextureID>(m_texture);
    }
    uint32_t width() const
    {
        return m_image.desc().width;
    }
    uint32_t height() const
    {
        return m_image.desc().height;
    }

  private:
    void release();

    const VulkanContext& m_ctx;
    Image m_image;
    VkDescriptorSet m_texture = VK_NULL_HANDLE;
    std::array<Buffer, 3> m_staging; // more than there are frames in flight
    size_t m_next = 0;
    bool m_pending = false; // m_staging[m_next] has a new picture
    bool m_drawn = false;   // the image has content
};

} // namespace mesh_tools::viewer
