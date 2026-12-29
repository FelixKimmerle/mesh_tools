#pragma once

#include "anaglyph.hpp"
#include "viewport_renderer.hpp"
#include "vulkan/gpu_timer.hpp"
#include "vulkan/pipeline.hpp"
#include "vulkan/render_target.hpp"
#include "vulkan/sampled_image_set.hpp"

#include <Eigen/Dense>
#include <imgui.h>
#include <volk.h>

#include <array>
#include <cstdint>
#include <optional>
#include <span>

namespace mesh_tools::viewer
{

class VulkanContext;

// A 3D view for glasses with colored lenses. The view's own ViewportRenderer draws what the left eye sees, one in here
// what the right eye sees, and both become one picture (shaders/anaglyph.frag).
class StereoPicture
{
  public:
    // `samples`: like the view's renderer.
    StereoPicture(const VulkanContext& ctx, VkSampleCountFlagBits samples);
    ~StereoPicture();
    StereoPicture(const StereoPicture&) = delete;
    StereoPicture& operator=(const StereoPicture&) = delete;

    // As large as the view's renderer, whenever that has got its size.
    void resize(const ViewportRenderer& left);
    // How long it may wait for the order of transparent surfaces (ViewportRenderer::set_max_sorting_ms()).
    void set_max_sorting_ms(double ms)
    {
        m_max_sorting_ms = ms;
    }

    // Records everything for one picture. `middle`: the view of the point between the eyes. The rest: see
    // ViewportRenderer::record().
    void record(VkCommandBuffer cb, const ViewportRenderer& left, const Frustum& middle,
                const std::array<Frustum, 2>& eyes, std::span<const DrawItem> items,
                std::span<const GlyphDrawItem> glyphs, std::span<const HighlightItem> highlight,
                const RenderSettings& settings, std::span<const MarkItem> marks, const RoomItems& room,
                const stereo::Mix& mix);

    // Two pictures that are there already, instead of the view: those for the eyes of a headset.
    struct Pair
    {
        std::array<VkImageView, 2> images{};            // values of a display, SHADER_READ_ONLY_OPTIMAL
        std::array<uint64_t, 2> numbers{};              // others for every new image
        Eigen::Vector2f part = Eigen::Vector2f::Ones(); // how much of the images they fill, from the top left
        std::array<Frustum, 2> eyes;                    // what they show
    };
    // `places`: where the view is in them (stereo::common_picture()).
    void record_pair(VkCommandBuffer cb, const Pair& pair, const std::array<stereo::PicturePlace, 2>& places,
                     const stereo::Mix& mix);

    // Something to look at through the glasses, to set them up.
    enum class Test
    {
        WhichEye,    // the left eye sees a circle, the right one a square
        GhostsLeft,  // the left eye should see nothing of the squares for the right one
        GhostsRight, // the other way round
        Balance,     // a square for each eye, equally bright
        Curve,       // lines of black and white, and the gray that should be as bright
        Depth,       // rings from the front to the back
    };
    // `depth`: of Test::Depth, from the front to the back, as a share of the picture's width.
    void record_test(VkCommandBuffer cb, Test test, float depth, const stereo::Mix& mix);

    ImTextureID texture_id() const
    {
        return m_target.texture_id();
    }
    bool ready() const
    {
        return m_target.valid();
    }
    VkImage image() const // SHADER_READ_ONLY_OPTIMAL
    {
        return m_target.displayed_image();
    }
    // The last picture shows an older order of transparent surfaces: draw it again.
    bool sorting() const
    {
        return !m_order.up_to_date();
    }
    double gpu_ms() const; // without the left eye's picture

  private:
    void put_together(VkCommandBuffer cb, const std::array<VkDescriptorSet, 2>& sets, const Eigen::Vector2f& part,
                      const std::array<Eigen::Vector4f, 2>& places, const stereo::Mix& mix);

    const VulkanContext& m_ctx;
    ViewportRenderer m_right;
    RenderTarget m_target;
    SurfaceOrder m_order; // of transparent surfaces, for both eyes
    double m_max_sorting_ms = SurfaceOrder::wait;
    std::array<SampledImageSet, 2> m_images;       // left, right
    std::array<SampledImageSet, 2> m_other_images; // record_pair()
    std::array<uint64_t, 2> m_other_numbers{};
    Pipeline m_pipeline;
    Pipeline m_test_pipeline;
    GpuTimer m_timer;
};

} // namespace mesh_tools::viewer
