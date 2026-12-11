#pragma once

#include "core/mesh_types.hpp"
#include "scene/selection.hpp"

#include <optional>
#include <string>

namespace mesh_tools::viewer
{

struct LauncherResult
{
    // If set: add this generated mesh to the scene.
    std::optional<std::pair<std::string, proc::Mesh64>> generated_mesh;
    // If non-empty: add this filter type (from filter_types()) on `filter_input`.
    std::string filter_type;
    ObjectId filter_input = 0;
};

// ParaView-style Quick Launcher modal (Ctrl+Space): fuzzy search over all mesh_proc
// generators (with inline opt-out default parameters) and all registered filters.
class QuickLauncher
{
  public:
    void open();
    bool is_open() const
    {
        return m_open;
    }

    // Draw the modal if open. `target_mesh` is the currently selected (or default) mesh id
    // for filter items, with `target_name` shown in the footer.
    LauncherResult draw(ObjectId target_mesh, const std::string& target_name);

  private:
    struct GeneratorParams
    {
        // Spheres
        float radius = 1.0f;
        int level = 3;
        int cube_n = 8;
        bool cube_mixed = false;
        int uv_lon = 48;
        int uv_lat = 24;
        // Box
        float box_size[3] = {1.0f, 1.0f, 1.0f};
        int box_n[3] = {4, 4, 4};
        bool box_tris = false;
        // Torus
        float torus_R = 1.0f;
        float torus_r = 0.3f;
        int torus_nu = 48;
        int torus_nv = 16;
        bool torus_tris = true;
        // 2D curves
        int circle_n = 64;
        float ann_outer = 1.0f;
        float ann_inner = 0.5f;
        int ann_n_outer = 64;
        int ann_n_inner = 32;
        float rect_size[2] = {1.0f, 1.0f};
        int rect_n[2] = {4, 4};
        // Shared center
        float center[3] = {0.0f, 0.0f, 0.0f};
    };

    enum class GenKind
    {
        Icosphere,
        Octasphere,
        Cubesphere,
        UvSphere,
        Box,
        Torus,
        Circle,
        Annulus,
        Rectangle,
    };

    void draw_generator_params(GenKind kind);
    std::pair<std::string, proc::Mesh64> build_generator(GenKind kind) const;

    bool m_open = false;
    bool m_focus_input = false;
    char m_query[128] = {};
    int m_selected = 0;
    GeneratorParams m_params{};
};

} // namespace mesh_tools::viewer
