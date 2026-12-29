#pragma once

namespace mesh_tools::viewer
{
class VulkanContext;
}

// Opening another mesh from the menu inside VR: the list of a folder, the file that takes the place of the scene,
// and the menu's page.
void test_open_mesh(const mesh_tools::viewer::VulkanContext& ctx);
