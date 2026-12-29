#pragma once

#include <filesystem>

namespace mesh_tools::viewer
{
class VulkanContext;
}

// Tests of stereo for glasses with colored lenses without a GPU: colors, eyes, settings.
void test_stereo();
// The pictures. `out_dir`: where to put them, for looking at them (empty: nowhere).
void test_stereo_rendering(const mesh_tools::viewer::VulkanContext& ctx, const std::filesystem::path& out_dir);
