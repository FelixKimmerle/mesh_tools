// The GPU interface without a GPU backend (build option --gpu=off): nothing is available,
// every assembly runs on the CPU. With a backend, src/gpu/pair_engine.cu defines these.
#include <mesh_bem/gpu/gpu.hpp>

#ifndef MESH_BEM_GPU

namespace mesh_tools::bem::gpu
{
bool enabled()
{
    return false;
}
void set_enabled(bool)
{
}
bool available()
{
    return false;
}
std::string device_info()
{
    return "none (built without GPU support, build with ./nobcpp --gpu=hip|cuda)";
}
const char* backend()
{
    return "off";
}
std::size_t min_pairs()
{
    return 0;
}
std::unique_ptr<PairEngine> PairEngine::create(const OperatorDesc&, const SpaceTable&, const SpaceTable&)
{
    return nullptr;
}
} // namespace mesh_tools::bem::gpu

#endif
