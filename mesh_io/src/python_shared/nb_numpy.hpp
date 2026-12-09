#pragma once
// NumPy helpers shared by the nanobind modules of mesh_tools (mesh_proc, mesh_bem); on the
// include path of every module built with mesh_tools_build::add_python_module().
#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>

#include <utility>
#include <vector>

namespace mesh_tools::python
{

template <class T> using Array = nanobind::ndarray<nanobind::numpy, T>;

// A NumPy array that takes ownership of `values` (row-major, the given shape): no copy, the
// vector lives as long as the array.
template <class T> Array<T> to_numpy(std::vector<T> values, std::vector<size_t> shape)
{
    auto* data = new std::vector<T>(std::move(values));
    nanobind::capsule owner(data, [](void* p) noexcept { delete static_cast<std::vector<T>*>(p); });
    return Array<T>(data->data(), shape.size(), shape.data(), owner);
}

} // namespace mesh_tools::python
