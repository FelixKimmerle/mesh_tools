#pragma once

namespace mesh_tools::viewer
{
class VulkanContext;
}

// Transparent surfaces: drawn from far to near (render/surface_order.hpp).
void test_surface_order(const mesh_tools::viewer::VulkanContext& ctx);
