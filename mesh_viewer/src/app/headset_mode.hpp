#pragma once

#include "headset_props.hpp"
#include "headset_spectator.hpp"
#include "headset_tools.hpp"
#include "immersive/headset/headset_connection.hpp"
#include "immersive/headset/headset_settings.hpp"
#include "immersive/headset/picture_pace.hpp"
#include "immersive/headset/picture_times.hpp"
#include "immersive/headset/scene_hands.hpp"
#include "platform/gpu_load.hpp"
#include "render/eye_picture.hpp"
#include "render/stereo_picture.hpp"
#include "render/view.hpp"
#include "scene/mesh_folder.hpp"
#include "scene/scene.hpp"
#include "scene/selection.hpp"
#include "ui/headset_ui.hpp"

#include <Eigen/Dense>

#include <array>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace mesh_tools::viewer
{

class VulkanContext;

// VR as part of the application (off until switched on): the scene stands in the room of somebody with
// a headset, who walks around it and moves it with their hands (SceneHands). Connects the headset
// (HeadsetConnection) to the scene, the 3D views in the window, the user interface and the settings file.
//
// The headset sets the pace: while running(), the main loop calls frame(), which waits for it, and
// draws the window only now and then.
class HeadsetMode
{
  public:
    // `retry_after`: how often it looks for a headset.
    HeadsetMode(const VulkanContext& ctx, Scene& scene, Selection& selection,
                std::chrono::milliseconds retry_after = std::chrono::seconds(2));
    ~HeadsetMode();
    HeadsetMode(const HeadsetMode&) = delete;
    HeadsetMode& operator=(const HeadsetMode&) = delete;

    headset::HeadsetSettings settings;
    bool panel_open = false;
    bool window_in_stereo = false; // the application's (StereoMode); the menu shows and changes it

    bool enabled() const
    {
        return m_connection.wanted();
    }
    void set_enabled(bool enabled); // connects and disconnects in update()
    void next_monitor_view();       // right eye -> left eye -> both -> the scene -> off

    // The settings file. `save`: save_settings() writes it if something changed.
    void load_settings(const std::filesystem::path& file, bool save);
    void save_settings();

    // Once per loop: connects (and keeps trying), notices when the headset is gone. True if there is
    // something new to show in the window.
    bool update();
    bool running() const; // the headset wants pictures
    struct Done
    {
        bool draw_window = true;                   // after it
        bool selected = false;                     // the selection has changed
        std::optional<std::filesystem::path> open; // they want to see this mesh ...
        bool add = false;                          // ... in the scene, rather than instead of it
    };
    // Waits until the headset needs its next picture and draws `view` there (after Scene::sync_views()).
    // `window_gpu_ms`: what the 3D views in the window cost, to see if there is time for it.
    Done frame(View& view, double window_gpu_ms = 0.0);

    // Where the scene is in the room, and what the hands do with it.
    const headset::SceneHands& hands() const
    {
        return m_hands;
    }
    // With the next picture, like the menu's button.
    void go_inside()
    {
        m_go_inside = true;
    }

    // --- The window ---
    // Before the user interface. `views`: the one the headset shows first (see HeadsetSpectator).
    void update_cameras(float dt, const std::vector<View*>& views);
    // Puts the parts of the scene where the hands have moved them (always the same as in the headset).
    void move_parts(ViewDrawLists& lists) const;
    void move_parts(std::vector<LabelSource>& sources) const;
    // The things in the room: hands, the menu, the person. Lines are added to `marks`.
    RoomItems add_room(const View& view, std::vector<MarkItem>& marks) const;
    // This view has the ID labels somebody with the headset sees: no others then.
    bool shows_labels(const View& view) const;
    // MonitorView::Off, and somebody wears the headset: the 3D views need not be drawn, and the window only now and
    // then.
    bool window_rests() const;
    // For ViewportPanelState: the pictures of both eyes instead of the view's, and a caption.
    bool shows_pictures() const;
    std::array<ImTextureID, 2> pictures() const;
    float picture_aspect() const;
    // The same for a window in stereo.
    std::optional<StereoPicture::Pair> stereo_pair() const;
    Eigen::Vector2f picture_part() const; // of the textures (from the top left)
    std::string caption() const;

    void draw_ui(bool panels);
    HeadsetStatus status() const;
    // What the GPU did for the last pictures, both eyes together: parts and their milliseconds.
    std::vector<std::pair<std::string, double>> gpu_sections() const;

    // Enough pictures were made, or there is no headset (batch screenshots).
    bool settled() const;
    // What the headset got last, next to a screenshot: "<name>_left_eye.png", "<name>_right_eye.png".
    void save_pictures(const std::filesystem::path& screenshot) const;

  private:
    // What the person has done with the menu and the hands: about the scene, so not before the picture is drawn.
    struct Wishes
    {
        std::optional<headset::SceneHands::Click> click;
        HeadsetMenuActions menu;
        ObjectId mesh = 0; // that the menu was about
    };

    void prepare(); // for a new session
    void release(); // it is gone
    void create_renderers();
    float image_resolution() const; // that m_eyes must have room for, with settings.resolution
    void choose_size();             // of the next pictures
    bool outer_saving_moves();      // somebody drags its slider right now
    std::optional<headset::HeadsetSession::Inset> menu_pictures(const headset::HeadsetFrame& frame, const View& view,
                                                                const RoomItems& room);
    Done draw_next(View& view, double window_gpu_ms);
    // Where the meshes stand in the scene before a hand moves them (m_beside), and how it has moved them.
    void set_beside(ViewDrawLists& lists) const;
    void move_by_hand(ViewDrawLists& lists) const;
    std::pair<Eigen::Vector3d, double> stand(const SceneObject& object) const; // its bounding sphere there
    void find_place(const std::vector<ObjectId>& known, const View& view);     // for the meshes that are new
    void see(const headset::HeadsetFrame& frame, const View& view);
    void place_scene(const View& view, const headset::SceneProbe& probe);
    Wishes use_hands(View& view, const headset::SceneProbe& probe);
    void write_texts(const View& view, const headset::SceneProbe& probe);
    bool shows_hints() const;                             // the cards beside the hands
    bool fulfill(const Wishes& wishes, const View& view); // true: the selection has changed
    // What the menu's time buttons move: the scene's shared timeline, or the view's time series.
    Transport* transport(const View& view);
    Tunnel tunnel(const View& view, size_t eye) const;
    Eigen::Vector3f light() const; // the direction to it, in the scene as it stands
    headset::SceneProbe probe(const View& view, const ViewDrawLists& lists) const;
    std::pair<Eigen::Vector3f, float> drawn_bounds() const; // m_bounds, and meshes that were taken out
    double gpu_ms() const;                                  // for the pictures of both eyes, and the menu's
    void finish_work();                                     // m_work
    bool worn() const; // somebody looks into the headset, and it knows where they are

    const VulkanContext& m_ctx;
    Scene& m_scene;
    Selection& m_selection;
    std::filesystem::path m_settings_file;
    headset::HeadsetSettings m_saved;
    bool m_focus_panel = false;

    headset::HeadsetConnection m_connection;
    bool m_resize = false;                                   // m_eyes, if they do not fit
    float m_image_resolution = 1.0f;                         // that they have room for
    EyeQuality m_quality;                                    // of m_eyes
    std::array<std::unique_ptr<EyePicture>, 2> m_eyes;       // left, right
    std::array<std::unique_ptr<EyePicture>, 2> m_menu_eyes;  // the menu alone, from the first time on that it is open
    bool m_menu_drawn = false;                               // in the last picture
    Eigen::Vector2i m_menu_pixels = Eigen::Vector2i::Zero(); // of these pictures
    std::pair<float, int> m_outer_saving{-1.0f, 0};          // the setting, and for how many pictures it was the same
    std::unique_ptr<SurfaceOrder> m_order;                   // of transparent surfaces, for both
    bool m_drawn = false;                                    // they hold a picture
    headset::PicturePace m_pace;
    headset::PictureTimes m_times;
    struct Work // on the last picture, and on the window after it
    {
        headset::PictureTime time;
        std::chrono::steady_clock::time_point start;
        double waited = 0.0;                          // s
        std::chrono::steady_clock::time_point window; // from here on it was for the window, if that was drawn
        bool with_window = false;
    };
    std::optional<Work> m_work;
    std::unique_ptr<GpuLoadOfOthers> m_runtime_load; // the headset's software, while there is a session

    headset::SceneHands m_hands;
    std::unordered_map<ObjectId, Eigen::Isometry3d> m_parts_before; // SceneHands::parts() of the last picture
    std::unique_ptr<HeadsetProps> m_props;
    std::unique_ptr<HeadsetTools> m_tools; // while there is a session
    MeshFolder m_folder;                   // that the menu shows
    HeadsetSpectator m_spectator;
    bool m_labels_waiting = false;                            // for the numbering of edges and faces
    double m_tunnel = 0.0;                                    // how far the view has narrowed, 0..1
    double m_seconds = 0.0;                                   // since the headset was put on
    std::optional<bool> m_hints;                              // switched on or off with a stick since then ...
    headset::Hints m_hints_setting = headset::Hints::AtFirst; // ... and since this was chosen
    double m_card_size = 1.0;                                 // see write_texts()
    headset::HeadsetFrame m_frame;                            // the last one with a valid head
    bool m_seen = false;                                      // there was one
    bool m_placed = false;
    bool m_go_inside = false; // asked for
    Eigen::Quaterniond m_facing = Eigen::Quaterniond::Identity();
    Eigen::Vector3d m_light = Eigen::Vector3d::UnitY(); // in the room, where it stays
    std::pair<Eigen::Vector3f, float> m_bounds{Eigen::Vector3f::Zero(), 0.0f};
    // Meshes that were added to the others although they lie far away in the coordinates of their file: they stand
    // beside them as long as VR is on, moved by this (scene).
    std::unordered_map<ObjectId, Eigen::Vector3d> m_beside;
    std::vector<ObjectId> m_objects; // of the scene, in the last picture
    uint64_t m_frames = 0;
    double m_seconds_per_frame = 0.0; // smoothed
};

} // namespace mesh_tools::viewer
