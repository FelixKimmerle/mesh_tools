#pragma once

#include "immersive/headset/headset_settings.hpp"
#include "immersive/headset/placement.hpp"
#include "immersive/headset/room_panel.hpp"
#include "immersive/headset/scene_hands.hpp"
#include "labels/spatial_labels.hpp"
#include "render/viewport_renderer.hpp"
#include "ui/canvas.hpp"
#include "ui/headset_menu.hpp"
#include "vulkan/buffer.hpp"

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace mesh_tools::viewer
{

class VulkanContext;

// What somebody in the scene sees that is written: the menu, ID labels, what the buttons do, and how much
// larger the scene is getting. Texts are drawn into images (Canvas) that hang in the room as rectangles.
//
// Once per picture of the headset: use_panel(), draw_menu(), draw_texts(), then record() before the pictures of
// the eyes; add() for every view that shows the room.
class HeadsetTools
{
  public:
    explicit HeadsetTools(const VulkanContext& ctx);

    headset::RoomPanel panel; // the menu

    // Shows or hides the menu when a menu button goes down, and lets the hands use it.
    void use_panel(double dt, const Eigen::Isometry3d& head, const std::array<headset::HandState, 2>& hands,
                   const headset::SceneHands& scene);
    // `pulse`: vibration of the hand that points at the menu.
    HeadsetMenuActions draw_menu(double dt, const HeadsetMenuState& state, std::array<float, 2>& pulse);

    struct Texts
    {
        SpatialLabels labels;
        std::array<std::vector<ControlHint>, 2> cards; // beside the hands; empty: none
        std::array<std::string, 2> captions;           // above them
        double card_size = 1.0;                        // of cards and captions
    };
    void draw_texts(double dt, Texts texts);

    void record(VkCommandBuffer cb);
    // As seen by somebody whose head is there. `labels`: with the ID labels.
    void add(const headset::Placement& place, const Eigen::Isometry3d& head,
             const std::array<headset::HandState, 2>& hands, bool labels, RoomItems& room,
             std::vector<MarkItem>& marks) const;

    // The menu alone, as add() has added it to `room`. None: it is closed.
    std::optional<RoomItems> menu_alone(const RoomItems& room) const;

  private:
    struct Tag // a text on the sheet
    {
        std::array<float, 4> part{};                    // of the image
        Eigen::Vector2d size = Eigen::Vector2d::Zero(); // pixels
    };
    struct Lines
    {
        Buffer buffer;
        uint32_t count = 0;
    };
    // Of the labeled elements: [0] inside, [1] on the surface, [2], [3] the same of their magnified copies.
    using LineSet = std::array<Lines, 4>;
    Tag draw_label(ImDrawList& list, const SpatialLabel& label);
    Tag draw_card(ImDrawList& list, const std::vector<ControlHint>& rows);
    Tag draw_caption(ImDrawList& list, const std::string& text);
    ImVec2 reserve(float width, float height, Tag& tag); // on the sheet
    void fill_lines();

    Canvas m_menu, m_sheet;
    HeadsetMenuPage m_page = HeadsetMenuPage::Scene;
    bool m_menu_button = false;
    bool m_shown = false;   // the menu, just now
    unsigned m_hovered = 0; // the widget pointed at

    Texts m_texts;
    std::vector<Tag> m_label_tags; // of m_texts.labels
    std::array<Tag, 2> m_card_tags, m_caption_tags;
    float m_row_x = 0.0f, m_row_y = 0.0f, m_row_height = 0.0f; // where the next text goes on the sheet
    // Pictures still being drawn use the last ones.
    std::array<LineSet, 6> m_lines;
    size_t m_line_set = 0;
};

} // namespace mesh_tools::viewer
