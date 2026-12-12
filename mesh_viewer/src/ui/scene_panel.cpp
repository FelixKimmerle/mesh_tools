#include "scene_panel.hpp"

#include "panel_names.hpp"
#include "render/view.hpp"
#include "theme.hpp"
#include "widgets.hpp"

#include <imgui.h>

#include <format>

namespace mesh_tools::viewer
{

namespace
{

// Click on an entity row: replace the selection, Shift / Ctrl+click adds or removes.
void click_select(Selection& selection, const SelectionItem& item)
{
    const ImGuiIO& io = ImGui::GetIO();
    if (io.KeyShift || io.KeyCtrl)
    {
        selection.toggle(item);
    }
    else
    {
        selection.set(item);
    }
}

// Right-aligned disabled count cell in the Scene table.
void draw_right_aligned_count(size_t count)
{
    const std::string text = widgets::format_count(count);
    const float w = ImGui::CalcTextSize(text.c_str()).x;
    const float avail = ImGui::GetContentRegionAvail().x;
    if (avail > w)
    {
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + avail - w);
    }
    ImGui::TextDisabled("%s", text.c_str());
}

// Visibility toggle that fits in a narrow table column.
bool visibility_toggle(const char* id, bool& visible)
{
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(1.0f, 1.0f));
    const bool changed = widgets::checkbox(id, &visible);
    ImGui::PopStyleVar();
    return changed;
}

// Shows / hides item `id` in view `v`. `visible` is the item's own flag: false hides it in
// every view (e.g. the input a filter replaces); showing it then shows it in this view only.
void set_shown(const std::vector<View*>& views, size_t v, uint64_t id, bool& visible, bool show)
{
    if (show)
    {
        if (!visible)
        {
            visible = true;
            for (size_t i = 0; i < views.size(); ++i)
            {
                if (i != v)
                {
                    views[i]->hidden.insert(id);
                }
            }
        }
        views[v]->hidden.erase(id);
    }
    else
    {
        views[v]->hidden.insert(id);
    }
}

class TreeDrawer
{
  public:
    TreeDrawer(Scene& scene, Selection& selection, bool reveal, ScenePanelActions& actions,
               const std::vector<View*>& views, size_t active)
        : m_scene(scene), m_selection(selection), m_reveal(reveal), m_actions(actions), m_views(views),
          m_active(active)
    {
    }

    void mesh_row(SceneObject& obj);
    void glyph_row(GlyphObject& g);
    void filter_row(FilterNode& node);

  private:
    // Filters fed by a data object (first input), then their outputs recursively.
    void children_of(ObjectId data);
    void block_rows(SceneObject& obj, const SelectionItem* primary, bool reveal_block);
    void mark_rows(const SceneObject& obj);
    void data_context_menu(ObjectId id, DataKind kind, bool* visible);
    void remove_item(ObjectId id);
    // One eye per view, from table column 2 on.
    void eyes(ObjectId id, bool& visible, const char* what);
    bool shown_in_active(ObjectId id, bool visible) const
    {
        return m_views[m_active]->shows(id, visible);
    }

    Scene& m_scene;
    Selection& m_selection;
    bool m_reveal;
    ScenePanelActions& m_actions;
    const std::vector<View*>& m_views;
    size_t m_active;
};

void TreeDrawer::eyes(ObjectId id, bool& visible, const char* what)
{
    for (size_t v = 0; v < m_views.size(); ++v)
    {
        ImGui::TableSetColumnIndex(int(2 + v));
        ImGui::PushID(int(v));
        bool shown = m_views[v]->shows(id, visible);
        if (visibility_toggle("##vis", shown))
        {
            set_shown(m_views, v, id, visible, shown);
        }
        widgets::item_tooltip(m_views.size() > 1 ? std::format("Show / hide {} in view {}", what, v + 1)
                                                 : std::format("Show / hide {}", what));
        ImGui::PopID();
    }
}

void TreeDrawer::remove_item(ObjectId id)
{
    const size_t extra = m_scene.dependents(id).size() - 1;
    const std::string label = extra > 0 ? std::format("Remove (and {} dependent item{})", extra, extra > 1 ? "s" : "")
                                        : std::string("Remove");
    if (ImGui::MenuItem(label.c_str()))
    {
        m_actions.remove = id;
    }
}

void TreeDrawer::data_context_menu(ObjectId id, DataKind kind, bool* visible)
{
    if (!ImGui::BeginPopupContextItem("##data_ctx"))
    {
        return;
    }
    if (kind == DataKind::Mesh && ImGui::MenuItem("Focus"))
    {
        m_actions.focus = id;
    }
    if (visible)
    {
        const bool shown = shown_in_active(id, *visible);
        if (ImGui::MenuItem(shown ? "Hide" : "Show"))
        {
            set_shown(m_views, m_active, id, *visible, !shown);
        }
    }
    if (ImGui::BeginMenu("Add filter"))
    {
        for (const auto& type : filter_types())
        {
            const bool fits = !type.inputs.empty() && type.inputs[0] == kind;
            if (ImGui::MenuItem(type.name, nullptr, false, fits))
            {
                m_actions.add_filter = ScenePanelActions::AddFilter{type.name, id};
            }
            widgets::item_tooltip(type.description);
        }
        ImGui::EndMenu();
    }
    ImGui::Separator();
    remove_item(id);
    ImGui::EndPopup();
}

void TreeDrawer::children_of(ObjectId data)
{
    for (const auto& node : m_scene.filters())
    {
        if (!node->inputs.empty() && node->inputs[0] == data)
        {
            filter_row(*node);
        }
    }
}

void TreeDrawer::mesh_row(SceneObject& obj)
{
    ImGui::PushID(static_cast<int>(obj.id));
    ImGui::TableNextRow();

    ImGui::TableSetColumnIndex(0);
    const bool obj_selected = m_selection.object_selected(obj.id);
    const SelectionItem* primary = m_selection.primary();
    ImGuiTreeNodeFlags flags = ImGuiTreeNodeFlags_SpanAvailWidth | ImGuiTreeNodeFlags_OpenOnArrow |
                               ImGuiTreeNodeFlags_OpenOnDoubleClick | ImGuiTreeNodeFlags_DefaultOpen;
    if (obj_selected)
    {
        flags |= ImGuiTreeNodeFlags_Selected;
    }
    const bool reveal_here = m_reveal && primary && primary->object == obj.id;
    const bool reveal_block = reveal_here && primary->kind != SelectionItem::Kind::Object;
    if (reveal_block)
    {
        ImGui::SetNextItemOpen(true);
    }
    const bool dim = !shown_in_active(obj.id, obj.visible);
    if (dim)
    {
        ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
    }
    const bool open = ImGui::TreeNodeEx("##mesh", flags, "%s", obj.name.c_str());
    if (dim)
    {
        ImGui::PopStyleColor();
    }
    if (reveal_here && !reveal_block)
    {
        ImGui::SetScrollHereY();
    }
    if (ImGui::IsItemClicked() && !ImGui::IsItemToggledOpen())
    {
        click_select(m_selection, SelectionItem::make_object(obj.id));
    }
    if (ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
    {
        m_actions.focus = obj.id;
    }
    widgets::item_tooltip(obj.producer ? std::format("mesh, output of {}", m_scene.name_of(obj.producer))
                                       : (obj.source.empty() ? obj.name : obj.source.string()));
    data_context_menu(obj.id, DataKind::Mesh, &obj.visible);

    ImGui::TableSetColumnIndex(1);
    draw_right_aligned_count(obj.info.num_cells);
    eyes(obj.id, obj.visible, "the mesh");

    if (open)
    {
        block_rows(obj, primary, reveal_block);
        mark_rows(obj);
        children_of(obj.id);
        ImGui::TreePop();
    }
    ImGui::PopID();
}

void TreeDrawer::block_rows(SceneObject& obj, const SelectionItem* primary, bool reveal_block)
{
    for (size_t b = 0; b < obj.info.blocks.size(); ++b)
    {
        const auto& block = obj.info.blocks[b];
        ImGui::PushID(static_cast<int>(b));
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);

        ImGuiTreeNodeFlags leaf =
            ImGuiTreeNodeFlags_Leaf | ImGuiTreeNodeFlags_NoTreePushOnOpen | ImGuiTreeNodeFlags_SpanAvailWidth;
        if (m_selection.block_selected(obj.id, static_cast<uint32_t>(b)))
        {
            leaf |= ImGuiTreeNodeFlags_Selected; // also when one of its cells is selected
        }
        const bool dim = !block.supported || !obj.visible || !obj.block_visible[b];
        if (dim)
        {
            ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
        }
        ImGui::TreeNodeEx("##block", leaf, "%s",
                          block.name.empty() ? block.element_type.c_str() : block.name.c_str());
        if (dim)
        {
            ImGui::PopStyleColor();
        }
        if (reveal_block && primary->block == b)
        {
            ImGui::SetScrollHereY();
        }
        if (ImGui::IsItemClicked())
        {
            click_select(m_selection, SelectionItem::make_block(obj.id, static_cast<uint32_t>(b)));
        }
        if (ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
        {
            m_actions.focus_selection = true; // the first click selected the block
        }
        widgets::item_tooltip(std::format("{}: {} {} cells{}", block.name, block.num_cells, block.element_type,
                                          block.supported ? "" : " (not supported, not shown)"));

        ImGui::TableSetColumnIndex(1);
        draw_right_aligned_count(block.num_cells);
        ImGui::TableSetColumnIndex(2);
        bool vis = obj.block_visible[b] != 0;
        ImGui::BeginDisabled(!block.supported);
        if (visibility_toggle("##blk_vis", vis))
        {
            obj.block_visible[b] = vis ? 1 : 0;
        }
        ImGui::EndDisabled();
        ImGui::PopID();
    }
}

void TreeDrawer::mark_rows(const SceneObject& obj)
{
    for (const auto& set : m_scene.mark_sets())
    {
        if (set->object != obj.id)
        {
            continue;
        }
        MarkSet& marks = *set;
        ImGui::PushID(int(marks.id));
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        const char* what = marks.kind == MarkSet::Kind::Nodes   ? "nodes"
                           : marks.kind == MarkSet::Kind::Edges ? "edges"
                           : marks.kind == MarkSet::Kind::Faces ? "faces"
                                                                : "cells";
        const ImVec4 c(marks.color[0], marks.color[1], marks.color[2], 1.0f);
        ImGui::ColorButton("##mark_color", c, ImGuiColorEditFlags_NoTooltip | ImGuiColorEditFlags_NoBorder,
                           ImVec2(ImGui::GetTextLineHeight(), ImGui::GetTextLineHeight()));
        ImGui::SameLine();
        const std::string name = marks.label.empty() ? std::format("marked {}", what) : marks.label;
        const bool dim = !shown_in_active(marks.id, marks.visible);
        if (dim)
        {
            ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
        }
        ImGui::TreeNodeEx("##marks", ImGuiTreeNodeFlags_Leaf | ImGuiTreeNodeFlags_NoTreePushOnOpen |
                                         ImGuiTreeNodeFlags_SpanAvailWidth,
                          "%s", name.c_str());
        if (dim)
        {
            ImGui::PopStyleColor();
        }
        if (ImGui::IsItemClicked())
        {
            click_select(m_selection, SelectionItem::make_object(marks.id)); // F: focus on them
        }
        if (ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
        {
            m_actions.focus_selection = true;
        }
        widgets::item_tooltip(std::format("{} marked {} of {} (double-click: focus)", marks.count(), what, obj.name));
        if (ImGui::BeginPopupContextItem("##marks_ctx"))
        {
            remove_item(marks.id);
            ImGui::EndPopup();
        }
        ImGui::TableSetColumnIndex(1);
        draw_right_aligned_count(marks.count());
        eyes(marks.id, marks.visible, "the marks");
        ImGui::PopID();
    }
}

void TreeDrawer::glyph_row(GlyphObject& g)
{
    ImGui::PushID(static_cast<int>(g.id));
    ImGui::TableNextRow();
    ImGui::TableSetColumnIndex(0);
    bool has_children = false;
    for (const auto& node : m_scene.filters())
    {
        has_children |= !node->inputs.empty() && node->inputs[0] == g.id;
    }
    ImGuiTreeNodeFlags flags =
        ImGuiTreeNodeFlags_SpanAvailWidth | ImGuiTreeNodeFlags_OpenOnArrow | ImGuiTreeNodeFlags_DefaultOpen;
    if (!has_children)
    {
        flags |= ImGuiTreeNodeFlags_Leaf;
    }
    if (m_selection.object_selected(g.id))
    {
        flags |= ImGuiTreeNodeFlags_Selected;
    }
    const bool dim = !shown_in_active(g.id, g.visible);
    if (dim)
    {
        ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
    }
    const bool open = ImGui::TreeNodeEx("##glyphs", flags, "%s", g.name.c_str());
    if (dim)
    {
        ImGui::PopStyleColor();
    }
    if (ImGui::IsItemClicked() && !ImGui::IsItemToggledOpen())
    {
        click_select(m_selection, SelectionItem::make_object(g.id));
    }
    widgets::item_tooltip(std::format("glyph set, output of {}", m_scene.name_of(g.producer)));
    data_context_menu(g.id, DataKind::Glyphs, &g.visible);

    ImGui::TableSetColumnIndex(1);
    draw_right_aligned_count(g.data ? g.data->size() : 0);
    widgets::item_tooltip("glyphs");
    eyes(g.id, g.visible, "the glyphs");
    if (open)
    {
        children_of(g.id);
        ImGui::TreePop();
    }
    ImGui::PopID();
}

void TreeDrawer::filter_row(FilterNode& node)
{
    ImGui::PushID(static_cast<int>(node.id));
    ImGui::TableNextRow();
    ImGui::TableSetColumnIndex(0);
    ImGuiTreeNodeFlags flags =
        ImGuiTreeNodeFlags_SpanAvailWidth | ImGuiTreeNodeFlags_OpenOnArrow | ImGuiTreeNodeFlags_DefaultOpen;
    if (m_selection.object_selected(node.id))
    {
        flags |= ImGuiTreeNodeFlags_Selected;
    }

    // Inputs spelled out, so it is always clear what a filter works on.
    std::string inputs;
    for (ObjectId in : node.inputs)
    {
        inputs += (inputs.empty() ? "" : ", ") + (in ? m_scene.name_of(in) : std::string("(none)"));
    }
    const bool failed = !node.error.empty();
    if (failed)
    {
        ImGui::PushStyleColor(ImGuiCol_Text, error_text_color());
    }
    const bool open = ImGui::TreeNodeEx("##filter", flags, "[f] %s", node.name.c_str());
    if (failed)
    {
        ImGui::PopStyleColor();
    }
    if (ImGui::IsItemClicked() && !ImGui::IsItemToggledOpen())
    {
        click_select(m_selection, SelectionItem::make_object(node.id));
    }
    widgets::item_tooltip(std::format("{} filter\ninput: {}{}", node.filter->type_name(), inputs,
                                      failed ? "\n\n" + node.error : std::string()));
    if (ImGui::BeginPopupContextItem("##filter_ctx"))
    {
        remove_item(node.id);
        ImGui::EndPopup();
    }
    ImGui::SameLine();
    ImGui::TextDisabled("<- %s", inputs.c_str());

    ImGui::TableSetColumnIndex(1);
    if (node.running() && (!node.progress || node.progress->visible()))
    {
        const auto p = node.progress ? node.progress->snapshot() : JobProgress::Snapshot{};
        ImGui::TextDisabled(p.fraction >= 0.0f ? "%3.0f %%" : "...", 100.0f * p.fraction);
    }
    else if (failed)
    {
        ImGui::TextColored(error_text_color(), "error");
    }

    if (open)
    {
        for (ObjectId out : node.outputs)
        {
            if (SceneObject* o = m_scene.find(out))
            {
                mesh_row(*o);
            }
            else if (GlyphObject* g = m_scene.find_glyphs(out))
            {
                glyph_row(*g);
            }
        }
        ImGui::TreePop();
    }
    ImGui::PopID();
}

} // namespace

ScenePanelActions draw_scene_panel(Scene& scene, Selection& selection, const std::array<float, 4>& highlight_color,
                                   bool reveal, const std::vector<View*>& views, size_t active)
{
    ScenePanelActions actions;
    ImGui::Begin(panel_names::scene);

    for (const auto& job : scene.jobs())
    {
        widgets::job_progress_bar(job.name, job.stage, job.fraction, -FLT_MIN);
    }

    if (scene.objects().empty())
    {
        widgets::wrapped_text("Nothing loaded. File > Open (Ctrl+O)");
        ImGui::End();
        return actions;
    }

    const ImGuiTableFlags table_flags = ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_RowBg |
                                        ImGuiTableFlags_ScrollY | ImGuiTableFlags_NoSavedSettings |
                                        ImGuiTableFlags_BordersInnerV;
    // Selected rows in the color of the 3D highlight (the theme's header gray is too subtle).
    const ImVec4 selected_color(highlight_color[0], highlight_color[1], highlight_color[2], 0.45f);
    ImGui::PushStyleColor(ImGuiCol_Header, selected_color);
    if (ImGui::BeginTable("##entities", int(2 + views.size()), table_flags))
    {
        // Fit the Size column tightly to the longest count currently in the scene (at least the header).
        float count_width = ImGui::CalcTextSize("Size").x;
        auto measure = [&](size_t n) {
            count_width = std::max(count_width, ImGui::CalcTextSize(widgets::format_count(n).c_str()).x);
        };
        for (const auto& obj : scene.objects())
        {
            measure(obj->info.num_cells);
            for (const auto& block : obj->info.blocks)
            {
                measure(block.num_cells);
            }
        }
        for (const auto& set : scene.mark_sets())
        {
            measure(set->count());
        }
        for (const auto& g : scene.glyph_objects())
        {
            measure(g->data ? g->data->size() : 0);
        }
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn("Name", ImGuiTableColumnFlags_WidthStretch | ImGuiTableColumnFlags_NoHide);
        ImGui::TableSetupColumn("Size", ImGuiTableColumnFlags_WidthFixed, count_width);
        // one eye column per 3D view, headed by its number (with several views)
        std::vector<std::string> headers;
        for (size_t v = 0; v < views.size(); ++v)
        {
            headers.push_back(views.size() > 1 ? std::format("{}##vis{}", v + 1, v) : std::format("##vis{}", v));
        }
        for (const std::string& h : headers)
        {
            ImGui::TableSetupColumn(h.c_str(), ImGuiTableColumnFlags_WidthFixed, ImGui::GetFrameHeight());
        }
        ImGui::TableHeadersRow();

        // Roots: loaded / generated data; derived data appears below the filter that made it.
        TreeDrawer tree(scene, selection, reveal, actions, views, active);
        for (const auto& obj : scene.objects())
        {
            if (!obj->producer)
            {
                tree.mesh_row(*obj);
            }
        }
        for (const auto& g : scene.glyph_objects())
        {
            if (!g->producer)
            {
                tree.glyph_row(*g);
            }
        }
        ImGui::EndTable();
    }
    ImGui::PopStyleColor();

    actions.key = widgets::panel_key(ImGui::IsWindowFocused(ImGuiFocusedFlags_RootAndChildWindows));
    ImGui::End();
    return actions;
}

} // namespace mesh_tools::viewer
