#pragma once

namespace mesh_tools::viewer
{
class VulkanContext;
}

// Images drawn with ImGui (Canvas), also when something goes wrong in the middle of it.
void test_canvas(const mesh_tools::viewer::VulkanContext& ctx);
