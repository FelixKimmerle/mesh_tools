#pragma once

#include "camera.hpp"
#include "vulkan/image.hpp"
#include "vulkan/pipeline.hpp"
#include "vulkan/sampled_image_set.hpp"

#include <Eigen/Dense>
#include <volk.h>

#include <array>
#include <cstdint>
#include <memory>
#include <optional>

namespace mesh_tools::viewer
{

class VulkanContext;

// Anti-aliasing over time. Every picture is drawn with the scene shifted by another part of a pixel (shift()) and mixed
// into the result so far, which is moved along with the head first: each pixel's depth says where it was. After a few
// pictures every pixel is the average of many places in it, for the price of one.
//
// The scene has to stand still in the frustums' coordinates. Whatever else moves (hands, the menu) is left as it is.
class PictureHistory
{
  public:
    // `samples`: of the depth image.
    PictureHistory(const VulkanContext& ctx, VkSampleCountFlagBits samples);
    ~PictureHistory();
    PictureHistory(const PictureHistory&) = delete;
    PictureHistory& operator=(const PictureHistory&) = delete;

    static bool supports(const VulkanContext& ctx, VkSampleCountFlagBits samples);

    // The pictures to come: values of a display, with alpha 1 where the scene is and 0 for the rest. Both images
    // in SHADER_READ_ONLY_OPTIMAL when record() is called. The device must be idle.
    void resize(VkExtent2D size, VkImageView picture, VkImageView depth);

    // How far the scene is shifted in the next picture, in pixels to the right and down. All of them together fill the
    // pixel evenly.
    Eigen::Vector2f shift() const;
    // Mixes in the picture that was drawn with it. `eye`: what is seen in the top left `part` of the image, without
    // the shift.
    void record(VkCommandBuffer cb, const Frustum& eye, VkExtent2D part);
    // The next picture starts anew.
    void forget();

    VkDescriptorSet result() const; // of a SampledImageSet, read between the pixels

    // From a pixel of a picture to where the same place of the scene was in another one before: rows for x, y and w,
    // for (x, y, 1, 1 / depth), y down.
    static Eigen::Matrix<double, 3, 4> way_back(const Frustum& now, VkExtent2D size, const Frustum& before,
                                                VkExtent2D size_before);

  private:
    void destroy();

    struct Result
    {
        Image image;
        VkFramebuffer framebuffer = VK_NULL_HANDLE;
        std::unique_ptr<SampledImageSet> set;
    };
    const VulkanContext& m_ctx;
    VkRenderPass m_pass = VK_NULL_HANDLE;
    SampledImageSet m_picture, m_depth;
    std::array<Result, 2> m_results;
    size_t m_last = 0; // the newer one
    Pipeline m_pipeline;
    VkExtent2D m_size{};
    uint32_t m_pictures = 0;
    struct Before
    {
        Frustum eye;
        VkExtent2D part{};
    };
    std::optional<Before> m_before;
};

} // namespace mesh_tools::viewer
