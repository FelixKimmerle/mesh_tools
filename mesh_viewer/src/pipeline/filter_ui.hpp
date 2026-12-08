#pragma once

#include "scene/mesh_info.hpp"

#include <imgui.h>

#include <algorithm>
#include <format>
#include <string>
#include <vector>

// Small UI helpers shared by the filters' parameter panels.
namespace mesh_tools::viewer::filter_ui
{

// Combo over the arrays of `fields` accepted by `accept`; returns true on change.
template <typename Accept>
bool field_combo(const char* label, const std::vector<FieldInfo>& fields, std::string& selected, Accept accept)
{
    bool changed = false;
    const std::string preview = selected.empty() ? std::string("(none)") : selected;
    if (ImGui::BeginCombo(label, preview.c_str()))
    {
        for (const auto& f : fields)
        {
            if (!accept(f))
            {
                continue;
            }
            const std::string item = std::format("{}  [{}]", f.name, f.components);
            if (ImGui::Selectable(item.c_str(), f.name == selected))
            {
                changed = f.name != selected;
                selected = f.name;
            }
        }
        ImGui::EndCombo();
    }
    return changed;
}

inline const FieldInfo* find_info(const std::vector<FieldInfo>& fields, const std::string& name)
{
    const auto it = std::find_if(fields.begin(), fields.end(), [&](const FieldInfo& f) { return f.name == name; });
    return it == fields.end() ? nullptr : &*it;
}

inline bool is_vector(const FieldInfo& f)
{
    return f.components == 2 || f.components == 3;
}

} // namespace mesh_tools::viewer::filter_ui
