#pragma once

#include <filesystem>

namespace mesh_tools::viewer
{
class VulkanContext;
}

// VR from the headset's side: connecting, pictures, buttons, and everything that can go wrong, with a pretended
// headset (fake_headset.hpp).
void test_headset_mode(const mesh_tools::viewer::VulkanContext& ctx);
// The whole application with it, off screen. `out_dir`: for its pictures (empty: not kept).
void test_headset_application(const std::filesystem::path& out_dir);
