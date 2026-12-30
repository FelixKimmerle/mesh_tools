#include "stereo_picture.hpp"

#include "platform/paths.hpp"
#include "vulkan/context.hpp"

namespace mesh_tools::viewer
{

using Eigen::Vector2f;
using Eigen::Vector4f;

namespace
{

struct Push // anaglyph.glsl
{
    std::array<Vector4f, 3> from_left;
    std::array<Vector4f, 3> from_right;
    Vector4f a = Vector4f::Zero();
    Vector4f b = Vector4f::Zero();
};
static_assert(sizeof(Push) == 128); // (all that every device has)

Push push_of(const stereo::Mix& mix, float extra_1 = 0.0f, float extra_2 = 0.0f)
{
    Push push;
    const std::array extras{mix.curve, extra_1, extra_2};
    for (int c = 0; c < 3; ++c)
    {
        push.from_left[size_t(c)] << mix.left.row(c).transpose(), mix.always[c];
        push.from_right[size_t(c)] << mix.right.row(c).transpose(), extras[size_t(c)];
    }
    return push;
}

} // namespace

StereoPicture::StereoPicture(const VulkanContext& ctx, VkSampleCountFlagBits samples)
    : m_ctx(ctx), m_right(ctx, samples), m_target(ctx, {.samples = VK_SAMPLE_COUNT_1_BIT}), m_order(ctx),
      m_images{{{ctx, VK_FILTER_LINEAR}, {ctx, VK_FILTER_LINEAR}}},
      m_other_images{{{ctx, VK_FILTER_LINEAR}, {ctx, VK_FILTER_LINEAR}}}, m_timer(ctx)
{
    m_pipeline = PipelineBuilder(ctx)
                     .depth(false, false)
                     .push_constant_size(sizeof(Push))
                     .descriptor_set_layout(m_images[0].layout())
                     .descriptor_set_layout(m_images[1].layout())
                     .shaders(shader_path("fullscreen.vert.spv"), shader_path("anaglyph.frag.spv"))
                     .build(m_target.render_pass());
    m_test_pipeline = PipelineBuilder(ctx)
                          .depth(false, false)
                          .push_constant_size(sizeof(Push))
                          .shaders(shader_path("fullscreen.vert.spv"), shader_path("anaglyph_test.frag.spv"))
                          .build(m_target.render_pass());
}

StereoPicture::~StereoPicture()
{
    m_ctx.wait_idle();
}

void StereoPicture::resize(const ViewportRenderer& left)
{
    if (!left.ready())
    {
        return;
    }
    const auto width = uint32_t(left.size().x()), height = uint32_t(left.size().y());
    m_right.resize(width, height);
    if (m_target.resize(width, height)) // (waits until the GPU is done with the old ones)
    {
        m_images[0].set_image(left.view());
        m_images[1].set_image(m_right.view());
    }
}

void StereoPicture::record(VkCommandBuffer cb, const ViewportRenderer& left, const Frustum& middle,
                           const std::array<Frustum, 2>& eyes, std::span<const DrawItem> items,
                           std::span<const GlyphDrawItem> glyphs, std::span<const HighlightItem> highlight,
                           const RenderSettings& settings, std::span<const MarkItem> marks, const RoomItems& room,
                           const stereo::Mix& mix)
{
    if (!ready())
    {
        return;
    }
    // What depends on where it is seen from is the same for both, or it would look different to each of them.
    RoomItems both = room;
    both.between_eyes = middle.eye.cast<float>();
    if (settings.show_surface && settings.surface_opacity < 1.0f)
    {
        m_order.update(items, 1.0f - settings.explode_value(), *both.between_eyes, m_max_sorting_ms);
        both.order = &m_order;
    }
    left.record(cb, eyes[0], items, glyphs, highlight, settings, marks, both);
    m_right.record(cb, eyes[1], items, glyphs, highlight, settings, marks, both);
    const Vector2f size = m_right.size();
    const Vector4f place(1.0f / size.x(), 1.0f / size.y(), 0.0f, 0.0f);
    put_together(cb, {m_images[0].set(), m_images[1].set()}, Vector2f::Ones(), {place, place}, mix);
}

void StereoPicture::record_pair(VkCommandBuffer cb, const Pair& pair, const std::array<stereo::PicturePlace, 2>& places,
                                const stereo::Mix& mix)
{
    if (!ready())
    {
        return;
    }
    for (size_t i = 0; i < 2; ++i)
    {
        if (m_other_numbers[i] != pair.numbers[i])
        {
            m_ctx.wait_idle();
            m_other_images[i].set_image(pair.images[i]);
            m_other_numbers[i] = pair.numbers[i];
        }
    }
    // Pixels -> -1..1 -> there -> 0..1.
    const Vector2f size = m_right.size();
    std::array<Vector4f, 2> from_pixels;
    for (size_t i = 0; i < 2; ++i)
    {
        const auto& [scale, offset] = places[i];
        from_pixels[i] << scale.cwiseQuotient(size), 0.5f * (offset - scale + Vector2f::Ones());
    }
    put_together(cb, {m_other_images[0].set(), m_other_images[1].set()}, pair.part, from_pixels, mix);
}

void StereoPicture::put_together(VkCommandBuffer cb, const std::array<VkDescriptorSet, 2>& sets, const Vector2f& part,
                                 const std::array<Vector4f, 2>& places, const stereo::Mix& mix)
{
    m_timer.begin(cb);
    m_target.begin(cb, {0.0f, 0.0f, 0.0f, 1.0f}, m_target.extent());
    m_pipeline.bind(cb);
    vkCmdBindDescriptorSets(cb, VK_PIPELINE_BIND_POINT_GRAPHICS, m_pipeline.layout(), 0, 2, sets.data(), 0, nullptr);
    Push push = push_of(mix, part.x(), part.y());
    push.a = places[0];
    push.b = places[1];
    m_pipeline.push_constants(cb, push);
    vkCmdDraw(cb, 3, 1, 0, 0);
    m_target.end(cb);
    m_timer.mark(cb, "stereo");
}

void StereoPicture::record_test(VkCommandBuffer cb, Test test, float depth, const stereo::Mix& mix)
{
    if (!ready())
    {
        return;
    }
    m_target.begin(cb, {0.0f, 0.0f, 0.0f, 1.0f}, m_target.extent());
    m_test_pipeline.bind(cb);
    Push push = push_of(mix);
    push.a << m_right.size(), float(test), depth;
    m_test_pipeline.push_constants(cb, push);
    vkCmdDraw(cb, 3, 1, 0, 0);
    m_target.end(cb);
}

double StereoPicture::gpu_ms() const
{
    return m_right.gpu_timer().total_ms() + m_timer.total_ms();
}

} // namespace mesh_tools::viewer
