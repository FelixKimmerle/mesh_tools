#pragma once

namespace mesh_tools::viewer
{
class VulkanContext;
}

// The parallax view: views through a window, several displays, head tracking, settings. No camera.
void test_parallax();
// The picture agrees with what the picker finds, for eyes in front of and beside the window.
void test_parallax_rendering(const mesh_tools::viewer::VulkanContext& ctx);
