#pragma once

namespace mesh_tools::viewer
{
class VulkanContext;
}

// Drawing big meshes fast must not change the picture: the compact copy of the surface has the same faces,
// and only what does not show is left out (render/display_surface.hpp, render/draw_chunks.hpp).
void test_draw_chunks(const mesh_tools::viewer::VulkanContext& ctx);
