#pragma once

#include "headset_tools.hpp"
#include "immersive/headset/headset_session.hpp"
#include "immersive/headset/headset_settings.hpp"
#include "immersive/headset/scene_hands.hpp"
#include "render/gpu_mesh.hpp"
#include "render/view.hpp"
#include "render/viewport_renderer.hpp"
#include "scene/scene.hpp"
#include "ui/headset_ui.hpp"
#include "vulkan/buffer.hpp"

#include <Eigen/Dense>

#include <array>
#include <chrono>
#include <filesystem>
#include <future>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace mesh_tools::viewer
{

class VulkanContext;

// VR as part of the application (off until switched on): the scene stands in the room of somebody with
// a headset, who walks around it and moves it with their hands (SceneHands). Connects the
// HeadsetSession to the scene, the 3D views in the window, the user interface and the settings file.
//
// The headset sets the pace: while running(), the main loop calls frame(), which waits for it, and
// draws the window only now and then.
class HeadsetMode
{
  public:
    HeadsetMode(const VulkanContext& ctx, const Scene& scene);
    ~HeadsetMode();
    HeadsetMode(const HeadsetMode&) = delete;
    HeadsetMode& operator=(const HeadsetMode&) = delete;

    headset::HeadsetSettings settings;
    bool panel_open = false;

    bool enabled() const
    {
        return m_wanted;
    }
    void set_enabled(bool enabled); // connects and disconnects in update()
    void next_monitor_view();       // right eye -> left eye -> both -> the scene

    // The settings file. `save`: save_settings() writes it if something changed.
    void load_settings(const std::filesystem::path& file, bool save);
    void save_settings();

    // Once per loop: connects (and keeps trying), notices when the headset is gone. True if there is
    // something new to show in the window.
    bool update();
    bool running() const; // the headset wants pictures
    // What there is to see, and to change with the menu inside VR.
    struct Shown
    {
        View& view;
        ViewDrawLists lists;
        std::vector<LabelSource> labels; // if ID labels are on
        std::span<const SelectionItem> selection;
        SceneObject* colored = nullptr; // see HeadsetMenuState
        Transport* time = nullptr;
    };
    struct Done
    {
        bool draw_window = true; // after it
        std::optional<headset::SceneHands::Click> click;
        std::optional<size_t> time_step; // of Shown::time
    };
    // Waits until the headset needs its next picture and draws it.
    Done frame(Shown shown);

    // --- The window ---
    // Before the user interface. `main` is the view the headset shows, the first in `views`: its camera
    // shows what HeadsetSettings::monitor says; in the others, one sees the person in the scene.
    void update_cameras(float dt, const std::vector<View*>& views);
    // Puts the parts of the scene where the hands have moved them (always the same as in the headset).
    void move_parts(ViewDrawLists& lists) const;
    void move_parts(std::vector<LabelSource>& sources) const;
    // The things in the room: hands, the menu, the person. Lines are added to `marks`.
    RoomItems add_room(const View& view, std::vector<MarkItem>& marks) const;
    // This view has the ID labels somebody with the headset sees: no others then.
    bool shows_labels(const View& view) const;
    // For ViewportPanelState: the pictures of both eyes instead of the view's, and a caption.
    bool shows_pictures() const;
    std::array<ImTextureID, 2> pictures() const;
    float picture_aspect() const;
    std::string caption() const;

    void draw_ui(bool panels);

    // Enough pictures were made, or there is no headset (batch screenshots).
    bool settled() const;
    // What the headset got last, next to a screenshot: "<name>_left_eye.png", "<name>_right_eye.png".
    void save_pictures(const std::filesystem::path& screenshot) const;

  private:
    using Clock = std::chrono::steady_clock;

    void start(std::unique_ptr<headset::HeadsetRuntime> runtime);
    void stop();
    void fail(const std::string& message);
    void create_renderers();
    void resize_pictures(); // to settings.resolution
    void place_scene(const View& view, const headset::SceneProbe& probe);
    Done use_hands(const Shown& shown, const headset::SceneProbe& probe);
    void write_texts(const Shown& shown, const headset::SceneProbe& probe);
    Tunnel tunnel(const View& view, size_t eye) const;
    headset::SceneProbe probe(const View& view, const ViewDrawLists& lists) const;
    headset::ClipRange clip(const Eigen::Vector3d& eye) const;
    DrawItem prop(const GpuMesh& mesh, const Eigen::Isometry3d& pose, const Eigen::Vector3d& offset,
                  const Eigen::Vector3d& size, const std::array<float, 4>& color) const;
    void add_floor(const View& view, std::vector<MarkItem>& marks) const;
    void add_hands(const View& view, RoomItems& room) const;
    void add_person(std::vector<DrawItem>& props) const;
    void frame_person(Camera& camera) const;
    HeadsetStatus status() const;
    bool worn() const; // somebody looks into the headset, and it knows where they are

    const VulkanContext& m_ctx;
    const Scene& m_scene;
    bool m_wanted = false;
    std::filesystem::path m_settings_file;
    headset::HeadsetSettings m_saved;

    std::future<std::unique_ptr<headset::HeadsetRuntime>> m_search;
    Clock::time_point m_next_search{};
    std::string m_problem; // why there is no headset
    bool m_focus_panel = false;
    std::unique_ptr<headset::HeadsetSession> m_session;
    headset::HeadsetSession::State m_state = headset::HeadsetSession::State::Idle;
    bool m_resize = false;                                   // the pictures
    int m_msaa = 0;                                          // of m_eyes
    std::array<std::unique_ptr<ViewportRenderer>, 2> m_eyes; // left, right
    bool m_drawn = false;                                    // they hold a picture

    headset::SceneHands m_hands;
    std::unique_ptr<HeadsetTools> m_tools; // while there is a session
    bool m_labels_waiting = false;         // for the numbering of edges and faces
    double m_tunnel = 0.0;                 // how far the view has narrowed, 0..1
    double m_seconds = 0.0;                // since the headset was put on
    headset::HeadsetFrame m_frame;         // the last one with a valid head
    bool m_seen = false;                   // there was one
    bool m_placed = false;
    Eigen::Quaterniond m_facing = Eigen::Quaterniond::Identity();
    std::pair<Eigen::Vector3f, float> m_bounds{Eigen::Vector3f::Zero(), 0.0f};
    uint64_t m_frames = 0;
    uint64_t m_late = 0;
    double m_seconds_per_frame = 0.0; // smoothed

    std::optional<Eigen::Isometry3d> m_steady_eye; // room; smoothed (HeadsetSettings::steady)
    // The spectators' camera (MonitorView::Scene) stands in the room: where the scene was when it was
    // last updated, and where the camera was before.
    std::optional<headset::Placement> m_spectator;
    std::optional<Camera> m_camera_before;
    const View* m_spectator_view = nullptr; // (only compared)

    // the shapes of the things in the room
    std::unique_ptr<GpuMesh> m_ball, m_ring, m_box;
    Buffer m_floor, m_ray;
    uint32_t m_floor_vertices = 0;
};

} // namespace mesh_tools::viewer
