#include "scene_panel.hpp"

#include "panel_names.hpp"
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
        selection.toggle(item);
    else
        selection.set(item);
}

// Visibility toggle that fits in a narrow table column.
bool visibility_toggle(const char* id, bool& visible)
{
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(1.0f, 1.0f));
    const bool changed = ImGui::Checkbox(id, &visible);
    ImGui::PopStyleVar();
    return changed;
}

} // namespace

ScenePanelActions draw_scene_panel(Scene& scene, Selection& selection, const std::array<float, 4>& highlight_color,
                                   bool reveal)
{
    ScenePanelActions actions;
    ImGui::Begin(panel_names::scene);

    if (scene.pending_imports() > 0)
        ImGui::TextColored(ImVec4(1, 1, 0, 1), "Loading %zu file(s) ...", scene.pending_imports());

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
    if (ImGui::BeginTable("##entities", 3, table_flags))
    {
        const float count_width = ImGui::CalcTextSize("000 000 000").x;
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn("Name", ImGuiTableColumnFlags_WidthStretch | ImGuiTableColumnFlags_NoHide);
        ImGui::TableSetupColumn("Cells", ImGuiTableColumnFlags_WidthFixed, count_width);
        ImGui::TableSetupColumn("##vis", ImGuiTableColumnFlags_WidthFixed, ImGui::GetFrameHeight());
        ImGui::TableHeadersRow();

        for (const auto& obj_ptr : scene.objects())
        {
            SceneObject& obj = *obj_ptr;
            ImGui::PushID(static_cast<int>(obj.id));
            ImGui::TableNextRow();

            // --- Mesh row ---
            ImGui::TableSetColumnIndex(0);
            const bool obj_selected = selection.object_selected(obj.id);
            const SelectionItem* primary = selection.primary();
            ImGuiTreeNodeFlags flags = ImGuiTreeNodeFlags_SpanAvailWidth | ImGuiTreeNodeFlags_OpenOnArrow |
                                       ImGuiTreeNodeFlags_OpenOnDoubleClick | ImGuiTreeNodeFlags_DefaultOpen;
            if (obj_selected)
                flags |= ImGuiTreeNodeFlags_Selected;
            const bool reveal_here = reveal && primary && primary->object == obj.id;
            const bool reveal_block = reveal_here && primary->kind != SelectionItem::Kind::Object;
            if (reveal_block)
                ImGui::SetNextItemOpen(true);
            if (!obj.visible)
                ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
            const bool open = ImGui::TreeNodeEx("##mesh", flags, "%s", obj.name.c_str());
            if (!obj.visible)
                ImGui::PopStyleColor();
            if (reveal_here && !reveal_block)
                ImGui::SetScrollHereY();
            if (ImGui::IsItemClicked() && !ImGui::IsItemToggledOpen())
                click_select(selection, SelectionItem::make_object(obj.id));
            if (ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
                actions.focus = obj.id;
            widgets::item_tooltip(obj.source.empty() ? obj.name : obj.source.string());
            if (ImGui::BeginPopupContextItem("##mesh_ctx"))
            {
                if (ImGui::MenuItem("Focus"))
                    actions.focus = obj.id;
                if (ImGui::MenuItem(obj.visible ? "Hide" : "Show"))
                    obj.visible = !obj.visible;
                ImGui::Separator();
                if (ImGui::MenuItem("Remove"))
                    actions.remove = obj.id;
                ImGui::EndPopup();
            }

            ImGui::TableSetColumnIndex(1);
            ImGui::TextDisabled("%s", widgets::format_count(obj.info.num_cells).c_str());
            ImGui::TableSetColumnIndex(2);
            visibility_toggle("##obj_vis", obj.visible);
            widgets::item_tooltip("Show / hide mesh");

            // --- Cell block rows ---
            if (open)
            {
                for (size_t b = 0; b < obj.info.blocks.size(); ++b)
                {
                    const auto& block = obj.info.blocks[b];
                    ImGui::PushID(static_cast<int>(b));
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);

                    ImGuiTreeNodeFlags leaf = ImGuiTreeNodeFlags_Leaf | ImGuiTreeNodeFlags_NoTreePushOnOpen |
                                              ImGuiTreeNodeFlags_SpanAvailWidth;
                    const bool block_selected = selection.block_selected(obj.id, static_cast<uint32_t>(b));
                    if (block_selected)
                        leaf |= ImGuiTreeNodeFlags_Selected; // also when one of its cells is selected
                    const bool dim = !block.supported || !obj.visible || !obj.block_visible[b];
                    if (dim)
                        ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
                    ImGui::TreeNodeEx("##block", leaf, "%s",
                                      block.name.empty() ? block.element_type.c_str() : block.name.c_str());
                    if (dim)
                        ImGui::PopStyleColor();
                    if (reveal_block && primary->block == b)
                        ImGui::SetScrollHereY();
                    if (ImGui::IsItemClicked())
                        click_select(selection, SelectionItem::make_block(obj.id, static_cast<uint32_t>(b)));
                    widgets::item_tooltip(std::format("{}: {} {} cells{}", block.name, block.num_cells,
                                                      block.element_type,
                                                      block.supported ? "" : " (not supported, not shown)"));

                    ImGui::TableSetColumnIndex(1);
                    ImGui::TextDisabled("%s", widgets::format_count(block.num_cells).c_str());
                    ImGui::TableSetColumnIndex(2);
                    bool vis = obj.block_visible[b] != 0;
                    ImGui::BeginDisabled(!block.supported);
                    if (visibility_toggle("##blk_vis", vis))
                        obj.block_visible[b] = vis ? 1 : 0;
                    ImGui::EndDisabled();
                    ImGui::PopID();
                }
                ImGui::TreePop();
            }
            ImGui::PopID();
        }
        ImGui::EndTable();
    }
    ImGui::PopStyleColor();

    ImGui::End();
    return actions;
}

} // namespace mesh_tools::viewer
