#pragma once

namespace mesh_tools::viewer
{
class VulkanContext;
}

// Tests that the picture for an eye is the same however it is put together, and that the parts drawn with less work
// look like the others (render/eye_picture.hpp).
void test_eye_picture(const mesh_tools::viewer::VulkanContext& ctx);
