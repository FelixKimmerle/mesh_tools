#pragma once

#include "mesh.hpp"
#include <string>
#include <unordered_map>
#include <variant>

namespace mesh_tools::io {

// The generic dictionary for format-specific arguments
using IOArgs = std::unordered_map<std::string, std::variant<bool, int, double, std::string>>;

// Function pointer signatures for the readers and writers
using ReaderFunc = DynamicMesh (*)(const std::string&, const IOArgs&);
using WriterFunc = void (*)(const DynamicMesh&, const std::string&, const IOArgs&);

// The central registry holding pointers to all format implementations
class FormatRegistry {
public:
    static std::unordered_map<std::string, ReaderFunc>& readers() {
        static std::unordered_map<std::string, ReaderFunc> instance;
        return instance;
    }
    static std::unordered_map<std::string, WriterFunc>& writers() {
        static std::unordered_map<std::string, WriterFunc> instance;
        return instance;
    }
};

// ========================================================================
// PUBLIC API: Inline dispatchers
// ========================================================================

// By marking these 'inline' and defining them in the header, the compiler 
// generates the code directly wherever this header is included, completely
// eliminating the "undefined reference" linker errors.

inline DynamicMesh read(const std::string& filepath, const IOArgs& args = {}) {
    std::string ext = filepath.substr(filepath.find_last_of('.') + 1);
    return FormatRegistry::readers().at(ext)(filepath, args);
}

template <typename T_INDEX, typename T_COORDS>
inline void write(const Mesh<T_INDEX, T_COORDS>& mesh, const std::string& filepath, const IOArgs& args = {}) {
    std::string ext = filepath.substr(filepath.find_last_of('.') + 1);
    
    if constexpr (std::is_same_v<T_INDEX, Dynamic> && std::is_same_v<T_COORDS, Dynamic>) {
        FormatRegistry::writers().at(ext)(mesh, filepath, args);
    } else {
        FormatRegistry::writers().at(ext)(mesh.to_dynamic(), filepath, args);
    }
}


} // namespace mesh_tools::io