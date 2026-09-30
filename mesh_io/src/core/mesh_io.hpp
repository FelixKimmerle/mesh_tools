#pragma once

#include "mesh.hpp"
#include <algorithm>
#include <cctype>
#include <stdexcept>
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

inline std::string get_extension(const std::string& filepath) {
    size_t pos = filepath.find_last_of('.');
    if (pos == std::string::npos)
        throw std::runtime_error("Cannot determine file format: '" + filepath + "' has no extension.");
    std::string ext = filepath.substr(pos + 1);
    std::transform(ext.begin(), ext.end(), ext.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return ext;
}

inline DynamicMesh read(const std::string& filepath, const IOArgs& args = {}) {
    return FormatRegistry::readers().at(get_extension(filepath))(filepath, args);
}

template <typename T_INDEX, typename T_COORDS>
inline void write(const Mesh<T_INDEX, T_COORDS>& mesh, const std::string& filepath, const IOArgs& args = {}) {
    const std::string ext = get_extension(filepath);

    if constexpr (std::is_same_v<T_INDEX, Dynamic> && std::is_same_v<T_COORDS, Dynamic>) {
        FormatRegistry::writers().at(ext)(mesh, filepath, args);
    } else {
        FormatRegistry::writers().at(ext)(mesh.to_dynamic(), filepath, args);
    }
}


} // namespace mesh_tools::io