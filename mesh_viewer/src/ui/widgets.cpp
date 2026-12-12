#include "widgets.hpp"

#include <imgui_internal.h>

#include <algorithm>
#include <cmath>
#include <format>

namespace mesh_tools::viewer::widgets
{

bool begin_property_table(const char* id)
{
    const ImGuiTableFlags flags = ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_BordersInnerV |
                                  ImGuiTableFlags_RowBg | ImGuiTableFlags_NoSavedSettings;
    if (!ImGui::BeginTable(id, 2, flags))
    {
        return false;
    }
    ImGui::TableSetupColumn("label", ImGuiTableColumnFlags_WidthStretch, 0.4f);
    ImGui::TableSetupColumn("value", ImGuiTableColumnFlags_WidthStretch, 0.6f);
    return true;
}

void end_property_table()
{
    ImGui::EndTable();
}

void property_row(std::string_view label, std::string_view value)
{
    ImGui::TableNextRow();
    ImGui::TableSetColumnIndex(0);
    ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
    wrapped_text(label);
    ImGui::PopStyleColor();
    ImGui::TableSetColumnIndex(1);
    wrapped_text(value);
}

void wrapped_text(std::string_view text)
{
    ImGui::PushTextWrapPos(0.0f); // wrap at the end of the cell / window
    ImGui::TextUnformatted(text.data(), text.data() + text.size());
    ImGui::PopTextWrapPos();
}

void help_marker(const char* text)
{
    ImGui::SameLine();
    ImGui::TextDisabled("(?)");
    item_tooltip(text);
}

void item_tooltip(std::string_view text)
{
    if (ImGui::BeginItemTooltip())
    {
        ImGui::PushTextWrapPos(ImGui::GetFontSize() * 30.0f);
        ImGui::TextUnformatted(text.data(), text.data() + text.size());
        ImGui::PopTextWrapPos();
        ImGui::EndTooltip();
    }
}

PanelKey panel_key(bool active)
{
    const ImGuiIO& io = ImGui::GetIO();
    if (!active || io.WantTextInput)
    {
        return PanelKey::None;
    }
    if (ImGui::IsKeyPressed(ImGuiKey_F, false))
    {
        if (io.KeyCtrl)
        {
            return io.KeyShift ? PanelKey::None : PanelKey::Center;
        }
        return io.KeyShift ? PanelKey::FitAll : PanelKey::Focus;
    }
    if (io.KeyCtrl && !io.KeyShift && ImGui::IsKeyPressed(ImGuiKey_A, false))
    {
        return PanelKey::SelectAll;
    }
    if (!io.KeyCtrl && !io.KeyShift && ImGui::IsKeyPressed(ImGuiKey_Delete, false))
    {
        return PanelKey::Delete;
    }
    return PanelKey::None;
}

bool checkbox(const char* label, bool* v)
{
    ImGuiWindow* window = ImGui::GetCurrentWindow();
    if (window->SkipItems)
    {
        return false;
    }
    const ImGuiStyle& style = ImGui::GetStyle();
    const ImGuiID id = window->GetID(label);
    const ImVec2 label_size = ImGui::CalcTextSize(label, nullptr, true);
    const float square_sz = ImGui::GetFrameHeight();
    const ImVec2 pos = window->DC.CursorPos;
    const ImRect total_bb(
        pos, ImVec2(pos.x + square_sz + (label_size.x > 0.0f ? style.ItemInnerSpacing.x + label_size.x : 0.0f),
                    pos.y + std::max(square_sz, label_size.y + style.FramePadding.y * 2.0f)));
    ImGui::ItemSize(total_bb, style.FramePadding.y);
    if (!ImGui::ItemAdd(total_bb, id))
    {
        return false;
    }

    bool hovered = false;
    bool held = false;
    const bool pressed = ImGui::ButtonBehavior(total_bb, id, &hovered, &held);
    if (pressed)
    {
        *v = !(*v);
        ImGui::MarkItemEdited(id);
    }

    const ImRect check_bb(pos, ImVec2(pos.x + square_sz, pos.y + square_sz));
    ImGui::RenderNavCursor(total_bb, id);
    ImGui::RenderFrame(check_bb.Min, check_bb.Max,
                       ImGui::GetColorU32((held && hovered) ? ImGuiCol_FrameBgActive
                                          : hovered         ? ImGuiCol_FrameBgHovered
                                                            : ImGuiCol_FrameBg),
                       true, style.FrameRounding);

    if (*v)
    {
        // Symmetric Glasscockpit inset square instead of the asymmetric ImGui checkmark.
        const float pad = std::max(3.0f, std::round(square_sz * 0.28f));
        window->DrawList->AddRectFilled(ImVec2(check_bb.Min.x + pad, check_bb.Min.y + pad),
                                        ImVec2(check_bb.Max.x - pad, check_bb.Max.y - pad),
                                        ImGui::GetColorU32(ImGuiCol_CheckMark), 0.0f);
    }

    if (label_size.x > 0.0f)
    {
        ImGui::RenderText(ImVec2(check_bb.Max.x + style.ItemInnerSpacing.x, check_bb.Min.y + style.FramePadding.y),
                          label);
    }
    return pressed;
}

void same_line_if_fits(float next_width)
{
    const ImGuiStyle& style = ImGui::GetStyle();
    const float right = ImGui::GetWindowPos().x + ImGui::GetWindowContentRegionMax().x;
    if (ImGui::GetItemRectMax().x + style.ItemSpacing.x + next_width <= right)
    {
        ImGui::SameLine();
    }
}

float checkbox_width(const char* label)
{
    return ImGui::GetFrameHeight() + ImGui::GetStyle().ItemInnerSpacing.x + ImGui::CalcTextSize(label, nullptr, true).x;
}

float button_width(const char* label, bool small)
{
    const float padding = small ? 0.0f : 2.0f * ImGui::GetStyle().FramePadding.x;
    return ImGui::CalcTextSize(label, nullptr, true).x + padding;
}

float item_width_for_labels(std::initializer_list<const char*> labels)
{
    float widest = 0.0f;
    for (const char* label : labels)
    {
        widest = std::max(widest, ImGui::CalcTextSize(label, nullptr, true).x);
    }
    return -(widest + ImGui::GetStyle().ItemInnerSpacing.x + 1.0f);
}

std::string format_count(size_t value)
{
    std::string digits = std::to_string(value);
    std::string out;
    out.reserve(digits.size() + digits.size() / 3);
    const size_t lead = digits.size() % 3;
    for (size_t i = 0; i < digits.size(); ++i)
    {
        if (i != 0 && (i - lead) % 3 == 0 && i >= lead)
        {
            out += ' ';
        }
        out += digits[i];
    }
    return out;
}

void job_progress_bar(std::string_view name, std::string_view stage, float fraction, float width)
{
    const std::string text = fraction >= 0.0f ? std::format("{}: {} ({:.0f} %)", name, stage, 100.0f * fraction)
                                              : std::format("{}: {}", name, stage);
    const float value = fraction >= 0.0f ? fraction : -1.0f * static_cast<float>(ImGui::GetTime());
    ImGui::ProgressBar(value, ImVec2(width, 0.0f), text.c_str());
}

} // namespace mesh_tools::viewer::widgets
