// volk's implementation (header-only mode): the Vulkan loader is opened at run time
// (libvulkan.so.1 / vulkan-1.dll) instead of being linked, see vulkan/loader.hpp.
#define VOLK_IMPLEMENTATION
#include <volk.h>
