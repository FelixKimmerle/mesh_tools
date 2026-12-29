#pragma once

#include "buffer.hpp"

#include <imgui.h>
#include <volk.h>

#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

namespace mesh_tools::viewer
{

class VulkanContext;

// The window swapchain, its render pass / framebuffers and the per-frame
// command buffers and synchronization.
//
// Each frame:
//   1. `record_before(cb)` records offscreen work (e.g. the 3D viewport pass)
//   2. the swapchain render pass is begun and the ImGui draw data recorded
//   3. the command buffer is submitted, then present() shows the image.
//
// Synchronization follows the usual pattern: `frames_in_flight` sets of
// {command buffer, fence, image-acquired semaphore}, plus one render-finished
// semaphore per swapchain image (so a semaphore is never reused while the
// presentation engine may still wait on it).
class Swapchain
{
  public:
    static constexpr uint32_t frames_in_flight = 2;

    // Takes ownership of `surface` (destroyed together with the swapchain).
    Swapchain(const VulkanContext& ctx, VkSurfaceKHR surface, int width, int height);
    ~Swapchain();

    Swapchain(const Swapchain&) = delete;
    Swapchain& operator=(const Swapchain&) = delete;

    // Recreates the swapchain if the framebuffer size changed or the last
    // acquire / present reported it as out of date. Returns true if recreated.
    bool update(int framebuffer_width, int framebuffer_height);

    using RecordFn = std::function<void(VkCommandBuffer)>;
    void render(ImDrawData* draw_data, const RecordFn& record_before = {});
    void present();

    void set_clear_color(const std::array<float, 4>& rgba);
    // Toggle VSync (FIFO vs MAILBOX / IMMEDIATE). Recreates the swapchain if the mode changes.
    void set_vsync(bool enabled);
    bool vsync() const
    {
        return m_vsync;
    }
    // Leave out a picture of the window rather than wait for the display, which may be asleep or have the
    // window hidden, while something else (a VR headset) needs its pictures in time.
    void set_waiting(bool wait)
    {
        m_acquire_timeout = wait ? UINT64_MAX : 2'000'000; // ns
    }

    // Screenshots of the whole window (3D view plus UI): request_capture() makes the
    // next render() copy its image to the CPU; take_capture() returns it once that
    // frame was submitted (waits for the GPU), as RGBA8 rows top to bottom.
    struct Capture
    {
        uint32_t width = 0, height = 0;
        std::vector<uint8_t> rgba;
    };
    void request_capture();
    std::optional<Capture> take_capture();

    uint32_t min_image_count() const
    {
        return m_min_image_count;
    }
    uint32_t image_count() const
    {
        return static_cast<uint32_t>(m_images.size());
    }
    VkRenderPass render_pass() const
    {
        return m_render_pass;
    }

  private:
    struct Frame
    {
        VkCommandPool pool = VK_NULL_HANDLE;
        VkCommandBuffer cb = VK_NULL_HANDLE;
        VkFence in_flight = VK_NULL_HANDLE;
        VkSemaphore image_acquired = VK_NULL_HANDLE;
    };

    void choose_surface_format();
    void create_render_pass();
    void create_frames();
    void create_swapchain(uint32_t width, uint32_t height);
    void destroy_swapchain_resources(); // views, framebuffers, per-image semaphores
    void record_capture(VkCommandBuffer cb);

    const VulkanContext& m_ctx;
    VkSurfaceKHR m_surface = VK_NULL_HANDLE;
    VkSurfaceFormatKHR m_format{};
    VkPresentModeKHR m_present_mode = VK_PRESENT_MODE_FIFO_KHR;
    std::vector<VkPresentModeKHR> m_present_modes;
    bool m_vsync = true;
    uint64_t m_acquire_timeout = UINT64_MAX; // ns
    uint32_t m_min_image_count = 2;

    VkSwapchainKHR m_swapchain = VK_NULL_HANDLE;
    VkExtent2D m_extent{};
    VkRenderPass m_render_pass = VK_NULL_HANDLE;
    std::vector<VkImage> m_images;
    std::vector<VkImageView> m_views;
    std::vector<VkFramebuffer> m_framebuffers;
    std::vector<VkSemaphore> m_render_finished; // per swapchain image

    std::array<Frame, frames_in_flight> m_frames{};
    uint32_t m_frame = 0;       // current frame-in-flight slot
    uint32_t m_image_index = 0; // acquired swapchain image
    bool m_image_acquired = false;
    bool m_needs_rebuild = false;
    VkClearValue m_clear{};

    bool m_capture_requested = false;
    bool m_capture_recorded = false; // copied in the last submitted frame
    VkExtent2D m_capture_extent{};
    Buffer m_capture;
};

} // namespace mesh_tools::viewer
