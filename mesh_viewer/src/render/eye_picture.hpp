#pragma once

#include "picture_history.hpp"
#include "viewport_renderer.hpp"
#include "vulkan/gpu_timer.hpp"
#include "vulkan/image.hpp"
#include "vulkan/image_frame.hpp"
#include "vulkan/pipeline.hpp"
#include "vulkan/sampled_image_set.hpp"

#include <Eigen/Dense>
#include <imgui.h>
#include <volk.h>

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace mesh_tools::viewer
{

class VulkanContext;

// How much work goes into which part of the picture for an eye.
struct EyeQuality
{
    int samples = 4;          // multisample anti-aliasing: of everything, or of the middle
    bool over_time = false;   // there also over several pictures (PictureHistory), as long as nothing is transparent
    float middle = 1.0f;      // size of the middle part, relative to the picture's; 1: there is only that
    float border = 0.6f;      // of the middle, which is round: where it fades into the rest, share of its radius
    int outer_samples = 1;    // anti-aliasing around it
    float outer_scale = 1.0f; // and how many pixels in each direction, per pixel of the picture

    bool operator==(const EyeQuality&) const = default;
};

// The picture for one eye of a headset. Its lenses are sharp only around the middle, and what is sent to it has fewer
// pixels outside. So the middle is drawn with all care into an image of its own, the whole view with less of it into
// another one, and both are put together in the headset's own image. The middle is an ellipse with a wide soft border:
// one sees corners and straight edges where none belong.
class EyePicture
{
  public:
    // `format`: of the headset's images, an sRGB format.
    EyePicture(const VulkanContext& ctx, const EyeQuality& quality, VkFormat format);
    ~EyePicture();
    EyePicture(const EyePicture&) = delete;
    EyePicture& operator=(const EyePicture&) = delete;

    // The headset's images, in pixels.
    void resize(uint32_t width, uint32_t height);
    // Pictures of up to `most` pixels, for smaller images of the headset. Those with more pixels than them fill them,
    // made smaller in the last step, which makes them smoother.
    void resize(VkExtent2D most, VkExtent2D images);
    // Only the top left part of them is used from now on (until resize()); costs nothing. `pixel_scale`: how many
    // pixels it has in each direction per pixel of a picture in which the sizes in RenderSettings are right.
    void draw_part(uint32_t width, uint32_t height, float pixel_scale);
    Eigen::Vector2f size() const;   // of that part
    VkExtent2D handed_over() const; // what of the headset's image it fills: as many pixels, or all there are
    // The middle is around this point of the view from now on (at depth 1, x right, y up). Straight ahead at first:
    // with the views of a headset that is not the middle of the picture.
    void look_at(const Eigen::Vector2f& point);

    // Lines about as thin as a pixel flicker while the head moves, whatever the anti-aliasing. This makes the middle
    // calmer. `sharpness`, 0 (soft and calmest) to 1; 0.5: as much detail as without it. None: off, as at first.
    void set_calm(const std::optional<float>& sharpness);

    // Only what lies inside of these four lines is there, the rest is transparent: a picture to lay over another one.
    // (a, b, c): a x + b y + c is the distance from the line, > 0 inside, in pixels of the picture. For a picture that
    // is all middle.
    using Outline = std::array<Eigen::Vector3f, 4>;
    void set_outline(const std::optional<Outline>& outline)
    {
        m_outline = outline;
    }

    // Draws into the image of `target`, which is in COLOR_ATTACHMENT_OPTIMAL afterwards. The views must live as long
    // as this. The rest: see ViewportRenderer::record().
    void record(VkCommandBuffer cb, VkImageView target, const Frustum& eye, std::span<const DrawItem> items,
                std::span<const GlyphDrawItem> glyphs, std::span<const HighlightItem> highlight,
                const RenderSettings& settings, std::span<const MarkItem> marks, const RoomItems& room);

    // The last picture once more, as it was handed over, for the window: into an image of its own, as large as the
    // headset's. Null before.
    void record_copy(VkCommandBuffer cb);
    ImTextureID copy() const
    {
        return m_copy_texture;
    }
    // The same, for shaders (values of a display). `copy_number()`: another one for every new image.
    VkImageView copy_view() const
    {
        return m_copy.view();
    }
    uint64_t copy_number() const
    {
        return m_copy_number;
    }
    RgbaImage read(); // the last picture; waits for the GPU

    // See ViewportRenderer.
    void set_skip_hidden(bool on);
    // GPU time, a few pictures behind: of everything, and of the parts.
    double gpu_ms() const;
    double last_gpu_ms() const; // of a single picture (the other two are smoothed)
    double copy_ms() const;     // of record_copy(), which the others leave out
    std::vector<std::pair<std::string, double>> gpu_sections() const;

    // Where the middle is in a picture of this size, in pixels, and what an eye sees in a part of it.
    static VkRect2D middle_of(const Frustum& eye, VkExtent2D picture, float middle,
                              const Eigen::Vector2f& look_at = Eigen::Vector2f::Zero());
    static Frustum part_of(const Frustum& eye, const Eigen::Vector2f& picture, const Eigen::Vector2f& from,
                           const Eigen::Vector2f& to);

  private:
    void put_together(VkCommandBuffer cb, VkFramebuffer target) const;
    VkFramebuffer framebuffer(VkImageView view);
    void drop_copy();

    const VulkanContext& m_ctx;
    EyeQuality m_quality;
    VkFormat m_format;
    ViewportRenderer m_middle;
    std::optional<ViewportRenderer> m_outer; // the whole view, if the middle is only a part of it
    VkExtent2D m_size{};                     // the most that can be drawn
    VkExtent2D m_images{};                   // the headset's
    VkExtent2D m_part{};
    float m_pixel_scale = 1.0f;
    Eigen::Vector2f m_look_at = Eigen::Vector2f::Zero();
    std::optional<float> m_calm;
    std::optional<Outline> m_outline;
    VkRect2D m_rect{}; // of the middle, in the last picture

    VkRenderPass m_pass = VK_NULL_HANDLE;
    SampledImageSet m_middle_image, m_outer_image;
    std::optional<PictureHistory> m_history;         // of the middle
    VkDescriptorSet m_middle_shown = VK_NULL_HANDLE; // m_middle_image, or what the history made of it
    Pipeline m_pipeline;
    std::vector<std::pair<VkImageView, VkFramebuffer>> m_framebuffers;
    GpuTimer m_timer; // of putting it together
    GpuTimer m_copy_timer;

    Image m_copy;
    ImTextureID m_copy_texture = 0;
    uint64_t m_copy_number = 0;
};

} // namespace mesh_tools::viewer
