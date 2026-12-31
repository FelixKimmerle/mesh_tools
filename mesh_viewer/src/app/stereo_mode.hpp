#pragma once

#include "immersive/stereo/stereo_eyes.hpp"
#include "immersive/stereo/stereo_settings.hpp"
#include "platform/displays.hpp"
#include "render/stereo_picture.hpp"
#include "render/view.hpp"
#include "scene/scene.hpp"
#include "ui/stereo_ui.hpp"

#include <Eigen/Dense>

#include <filesystem>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace mesh_tools::viewer
{

class VulkanContext;
class Window;

// A 3D view while stereo is on: its picture for both eyes, and where they are in the scene.
struct StereoView
{
    StereoView(const VulkanContext& ctx, VkSampleCountFlagBits samples) : picture(ctx, samples)
    {
    }
    StereoPicture picture;
    stereo::SteadyDepths depths;
    stereo::EyePair eyes; // distance 0: not yet
    StereoFigures figures;
};

// Stereo as part of the application (off until switched on): the 3D views for people with colored glasses, as many as
// find a place before the display. Works with every kind of view: the camera's, the window of the parallax view, and
// what somebody with a headset sees. Connects the pictures (StereoPicture) to the displays, the user interface and
// the settings file.
class StereoMode
{
  public:
    StereoMode(const VulkanContext& ctx, Window& window);

    stereo::StereoSettings settings;
    bool panel_open = false;

    bool enabled() const
    {
        return m_wanted;
    }
    void set_enabled(bool enabled); // from the next update() on (the frame in the making is not disturbed)
    void swap_eyes()
    {
        settings.swap_eyes = !settings.swap_eyes;
    }
    void move_out(float steps); // of the mouse wheel: the scene comes out of the display (< 0: goes into it)

    // The settings file. `save`: save_settings() writes it if something changed.
    void load_settings(const std::filesystem::path& file, bool save);
    void save_settings();

    void handle_event(const SDL_Event& event); // of the displays

    // Once per frame, before the user interface.
    void update(float dt);
    bool on() const // since the last update()
    {
        return m_on;
    }
    std::optional<float> field_of_view() const; // for the cameras of the views (radians), while it is on
    // Gives a view its picture for both eyes, or takes it away. Between two frames.
    void prepare(std::unique_ptr<StereoView>& view, VkSampleCountFlagBits samples) const;

    // Where a picture is shown.
    struct Place
    {
        std::string display;   // DisplayInfo::name
        float height = 300.0f; // of the picture, mm
    };
    Place in_window(float height) const; // of a view in the main window (in its coordinates)
    stereo::Mix window_mix() const;      // how the two pictures are put together there
    // From the window's display to those who watch, mm: `seen` by a camera, else what is set for that display, else
    // `usual`.
    float viewer_distance(std::optional<float> seen, float usual) const;

    // What a view shows.
    struct Shown
    {
        const ViewDrawLists& lists;
        std::span<const MarkItem> marks;
        const RenderSettings& settings;
        const RoomItems& room;
    };
    // Records the pictures of a view, or that to look at for the calibration. `left`: the view's renderer. `across`:
    // see stereo::eye_of().
    void record(VkCommandBuffer cb, StereoView& view, const ViewportRenderer& left, const Camera& camera,
                const Shown& shown, const Place& place, const Eigen::Vector3f& across = Eigen::Vector3f::UnitX());
    // What somebody with a headset sees, from their own pictures.
    void record_pair(VkCommandBuffer cb, StereoView& view, const ViewportRenderer& left,
                     const StereoPicture::Pair& pair, const Shown& shown, const Place& place);
    // The eyes are still on their way: keep drawing (render on demand).
    bool moving() const
    {
        return m_moving;
    }

    // `about`: what is not known here (all but `enabled` and `display`); the figures are those of the active view,
    // `viewer_distance` is the usual one.
    void draw_ui(bool panels, StereoPanelInfo about);
    // The view shows a picture for the calibration, and this is what to look for in it.
    bool testing() const
    {
        return m_on && m_test.has_value();
    }
    std::string caption() const;

  private:
    bool record_test(VkCommandBuffer cb, StereoView& view, const Place& place) const;

    const VulkanContext& m_ctx;
    Window& m_window;
    bool m_wanted = false;
    bool m_on = false;
    std::filesystem::path m_settings_file;
    stereo::StereoSettings m_saved;
    std::vector<DisplayInfo> m_displays;
    bool m_displays_changed = true;
    const DisplayInfo* m_display = nullptr; // the window's
    float m_dt = 0.0f;
    bool m_moving = false;
    bool m_focus_panel = false;
    std::optional<StereoPicture::Test> m_test;
};

} // namespace mesh_tools::viewer
