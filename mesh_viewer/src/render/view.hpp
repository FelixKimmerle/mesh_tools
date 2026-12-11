#pragma once

#include "camera.hpp"
#include "render_settings.hpp"
#include "scene/coloring.hpp"

#include <algorithm>
#include <cstdint>
#include <span>
#include <unordered_map>
#include <unordered_set>

namespace mesh_tools::viewer
{

// One look at a scene: the camera, display settings (edges, explode, lighting, labels,
// legends...), per-view visibility, and per-view coloring overrides.
struct View
{
    Camera camera;
    RenderSettings settings;
    // Scene items (meshes, glyph sets) hidden in this view; the others show where their own
    // `visible` flag (hidden everywhere, e.g. the input of a filter that replaces it) allows.
    std::unordered_set<uint64_t> hidden;
    // Per-object coloring overrides for this view. Objects without an entry use SceneObject::color.
    std::unordered_map<uint64_t, ColorBy> colors;
    // Views with this set follow each other's camera (the one the user moves leads).
    bool camera_linked = false;

    bool shows(uint64_t id, bool visible) const
    {
        return visible && !hidden.contains(id);
    }

    // Active coloring of object `id` in this view (its override, or `fallback` = SceneObject::color).
    const ColorBy& color_of(uint64_t id, const ColorBy& fallback) const
    {
        const auto it = colors.find(id);
        return it != colors.end() ? it->second : fallback;
    }

    // Mutable coloring override for object `id`, seeded from `fallback` on first edit.
    ColorBy& edit_color(uint64_t id, const ColorBy& fallback)
    {
        return colors.try_emplace(id, fallback).first->second;
    }
};

// Merges display settings across views for background scene work (exploded per-cell geometry
// and mesh topology for id labels).
inline RenderSettings merge_view_settings(std::span<const View* const> views)
{
    RenderSettings merged;
    if (views.empty())
    {
        return merged;
    }
    merged = views.front()->settings;
    for (const View* view : views)
    {
        const RenderSettings& s = view->settings;
        merged.explode.enabled = merged.explode.enabled || s.explode.enabled;
        merged.explode.value = std::max(merged.explode.value, s.explode.value);
        merged.labels.nodes = merged.labels.nodes || s.labels.nodes;
        merged.labels.edges = merged.labels.edges || s.labels.edges;
        merged.labels.faces = merged.labels.faces || s.labels.faces;
        merged.labels.elements = merged.labels.elements || s.labels.elements;
    }
    return merged;
}

} // namespace mesh_tools::viewer
