#include "imgui_layer.hpp"

#include "app/viewer_log.hpp"
#include "platform/paths.hpp"
#include "platform/window.hpp"
#include "theme.hpp"
#include "vulkan/context.hpp"
#include "vulkan/swapchain.hpp"
#include "vulkan/vk_check.hpp"

#include <imgui_impl_sdl3.h>
#include <imgui_impl_vulkan.h>
#include <implot.h>

#include <filesystem>
#include <unordered_map>
#include <stdexcept>
#include <utility>

namespace mesh_tools::viewer
{

namespace
{
constexpr const char* font_file = "IoskeleyMonoNerdFontMono-Regular.ttf";
// Id labels: the UI font for now (the 5x7 pixel font used before may not be redistributed); a
// separate entry, so a pixel font with a suitable license can take its place.
constexpr const char* label_font_file = "IoskeleyMonoNerdFontMono-Regular.ttf";
// The label font of each ImGui context (several: offscreen images and windows from Python).
std::unordered_map<ImGuiContext*, ImFont*> g_label_fonts;
constexpr float font_size = 20.0f;
// Number of textures ImGui may register (font atlas + viewport targets + future images).
constexpr uint32_t texture_pool_size = 16;
} // namespace

KeepImGuiContext::KeepImGuiContext()
    : m_context(ImGui::GetCurrentContext()), m_plot_context(ImPlot::GetCurrentContext())
{
}

KeepImGuiContext::~KeepImGuiContext()
{
    ImGui::SetCurrentContext(m_context);
    ImPlot::SetCurrentContext(m_plot_context);
}

ImGuiLayer::ImGuiLayer(const Window& window, const VulkanContext& ctx, const Swapchain& swapchain)
    : ImGuiLayer(ctx, swapchain.render_pass(), swapchain.min_image_count(), swapchain.image_count(),
                 window.content_scale(), &window)
{
}

ImGuiLayer::ImGuiLayer(const VulkanContext& ctx, VkRenderPass render_pass, float scale)
    : ImGuiLayer(ctx, render_pass, 2, 2, scale, nullptr)
{
}

ImGuiLayer::ImGuiLayer(const VulkanContext& ctx, VkRenderPass render_pass, uint32_t min_image_count,
                       uint32_t image_count, float scale, const Window* window)
    : m_window(window)
{
    IMGUI_CHECKVERSION();
    m_context = ImGui::CreateContext();
    ImGui::SetCurrentContext(m_context);
    m_plot_context = ImPlot::CreateContext();
    ImPlot::SetCurrentContext(m_plot_context);
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr; // the dock layout is built in code
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableGamepad;
    io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
    // io.ConfigFlags |= ImGuiConfigFlags_ViewportsEnable;   // Multi-Viewport / Platform Windows

    // Theme first, then scale: ScaleAllSizes() must see the theme's paddings.
    ImGui::StyleColorsDark();
    apply_glass_cockpit_theme();

    ImGuiStyle& style = ImGui::GetStyle();
    style.ScaleAllSizes(scale);
    style.FontScaleDpi = scale;
    // (without a window there is no display whose scale could take the place of this one)
    io.ConfigDpiScaleFonts = window != nullptr;
    io.ConfigDpiScaleViewports = window != nullptr;
    if (io.ConfigFlags & ImGuiConfigFlags_ViewportsEnable)
    {
        style.WindowRounding = 0.0f;
        style.Colors[ImGuiCol_WindowBg].w = 1.0f;
    }

    if (window && !ImGui_ImplSDL3_InitForVulkan(window->handle()))
    {
        throw std::runtime_error("ImGui_ImplSDL3_InitForVulkan failed");
    }
    if (!window)
    {
        io.BackendPlatformName = "mesh_viewer_offscreen";
        io.DisplaySize = ImVec2(1.0f, 1.0f);
    }

    ImGui_ImplVulkan_InitInfo info{};
    info.ApiVersion = VulkanContext::api_version;
    info.Instance = ctx.instance();
    info.PhysicalDevice = ctx.physical_device();
    info.Device = ctx.device();
    info.QueueFamily = ctx.queue_family();
    info.Queue = ctx.queue();
    info.PipelineCache = ctx.pipeline_cache();
    info.DescriptorPoolSize = texture_pool_size; // let the backend own its descriptor pool
    info.MinImageCount = min_image_count;
    info.ImageCount = image_count;
    info.Allocator = ctx.allocator();
    info.PipelineInfoMain.RenderPass = render_pass;
    info.PipelineInfoMain.Subpass = 0;
    info.PipelineInfoMain.MSAASamples = VK_SAMPLE_COUNT_1_BIT;
    info.CheckVkResultFn = check_vk_result;
    if (!ImGui_ImplVulkan_Init(&info))
    {
        if (window)
        {
            ImGui_ImplSDL3_Shutdown();
        }
        ImPlot::DestroyContext();
        ImGui::DestroyContext();
        throw std::runtime_error("ImGui_ImplVulkan_Init failed");
    }

    const std::filesystem::path font = resource_path(font_file);
    if (std::filesystem::exists(font))
    {
        ImFontConfig config;
        config.OversampleH = 4;
        config.OversampleV = 4;
        io.Fonts->AddFontFromFileTTF(font.string().c_str(), font_size, &config);
    }
    else
    {
        viewer_log.warning("Font not found ({}), using the ImGui default font.", font.string());
        io.Fonts->AddFontDefault(); // the first font is the default: not the label font
    }

    // Id labels: their own font entry (label_font_file). Sizes are chosen per label at draw
    // time (ImGui >= 1.92 rasterizes fonts at any size on demand).
    const std::filesystem::path labels = resource_path(label_font_file);
    if (std::filesystem::exists(labels))
    {
        ImFontConfig config;
        config.PixelSnapH = true;
        g_label_fonts[m_context] = io.Fonts->AddFontFromFileTTF(labels.string().c_str(), font_size, &config);
    }
    else
    {
        viewer_log.warning("Label font not found ({}), id labels use the default font.", labels.string());
    }
}

ImFont* ImGuiLayer::label_font()
{
    const auto it = g_label_fonts.find(ImGui::GetCurrentContext());
    return it != g_label_fonts.end() && it->second ? it->second : ImGui::GetFont();
}

ImGuiLayer::~ImGuiLayer()
{
    make_current();
    g_label_fonts.erase(m_context);
    ImGui_ImplVulkan_Shutdown();
    if (m_window)
    {
        ImGui_ImplSDL3_Shutdown();
    }
    ImPlot::DestroyContext(m_plot_context);
    ImGui::DestroyContext(m_context);
}

void ImGuiLayer::make_current() const
{
    ImGui::SetCurrentContext(m_context);
    ImPlot::SetCurrentContext(m_plot_context);
}

void ImGuiLayer::begin_frame()
{
    make_current();
    ImGui_ImplVulkan_NewFrame();
    if (m_window)
    {
        ImGui_ImplSDL3_NewFrame();
    }
    ImGui::NewFrame();
}

void ImGuiLayer::begin_offscreen_frame(float width, float height, float dt)
{
    make_current();
    ImGuiIO& io = ImGui::GetIO();
    io.DisplaySize = ImVec2(width, height);
    io.DisplayFramebufferScale = ImVec2(1.0f, 1.0f);
    io.DeltaTime = dt;
    ImGui_ImplVulkan_NewFrame();
    ImGui::NewFrame();
}

ImDrawData* ImGuiLayer::end_frame()
{
    ImGui::Render();
    ImDrawData* data = ImGui::GetDrawData();
    const bool minimized = data->DisplaySize.x <= 0.0f || data->DisplaySize.y <= 0.0f;
    return minimized ? nullptr : data;
}

void ImGuiLayer::abandon_frame()
{
    make_current();
    ImGuiIO& io = ImGui::GetIO();
    // Closes by itself what is still open. Whoever threw the error says what was wrong.
    const bool asserts = std::exchange(io.ConfigErrorRecoveryEnableAssert, false);
    const bool messages = std::exchange(io.ConfigErrorRecoveryEnableDebugLog, false);
    const bool tooltip = std::exchange(io.ConfigErrorRecoveryEnableTooltip, false);
    ImGui::EndFrame();
    io.ConfigErrorRecoveryEnableAssert = asserts;
    io.ConfigErrorRecoveryEnableDebugLog = messages;
    io.ConfigErrorRecoveryEnableTooltip = tooltip;
}

void ImGuiLayer::render_platform_windows()
{
    if (ImGui::GetIO().ConfigFlags & ImGuiConfigFlags_ViewportsEnable)
    {
        ImGui::UpdatePlatformWindows();
        ImGui::RenderPlatformWindowsDefault();
    }
}

} // namespace mesh_tools::viewer
