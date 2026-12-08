#pragma once

#include "mesh.hpp"
#include <algorithm>
#include <cctype>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <variant>

namespace mesh_tools::io
{

// The generic dictionary for format-specific arguments
using IOArgs = std::unordered_map<std::string, std::variant<bool, int, double, std::string>>;

// Function pointer signatures for the readers and writers
using ReaderFunc = DynamicMesh (*)(const std::string&, const IOArgs&);
using WriterFunc = void (*)(const DynamicMesh&, const std::string&, const IOArgs&);

// The central registry holding pointers to all format implementations
class FormatRegistry
{
  public:
    static std::unordered_map<std::string, ReaderFunc>& readers()
    {
        static std::unordered_map<std::string, ReaderFunc> instance;
        return instance;
    }
    static std::unordered_map<std::string, WriterFunc>& writers()
    {
        static std::unordered_map<std::string, WriterFunc> instance;
        return instance;
    }
};

// Registers all built-in formats (VTU, ...). Thread-safe and idempotent.
// Called automatically by read() and write().
void register_builtin_formats();

// ========================================================================
// PUBLIC API: Inline dispatchers
// ========================================================================

// Typed IOArgs extractors with clear error messages (instead of raw std::bad_variant_access).
template <typename T> inline T arg_as(const IOArgs& args, const std::string& key, T default_value)
{
    const auto it = args.find(key);
    if (it == args.end())
    {
        return default_value;
    }
    if (const auto* val = std::get_if<T>(&it->second))
    {
        return *val;
    }
    throw std::invalid_argument("Invalid type for IO option '" + key + "'.");
}

inline std::string get_extension(const std::string& filepath)
{
    std::string ext = std::filesystem::path(filepath).extension().string();
    if (ext.size() <= 1 || ext.front() != '.')
    {
        throw std::runtime_error("Cannot determine file format: '" + filepath + "' has no extension.");
    }
    ext.erase(0, 1);
    std::transform(ext.begin(), ext.end(), ext.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return ext;
}

inline std::string resolve_format(const std::string& filepath, const IOArgs& args)
{
    if (const auto it = args.find("file_format"); it != args.end())
    {
        const auto* fmt_ptr = std::get_if<std::string>(&it->second);
        if (!fmt_ptr)
        {
            throw std::invalid_argument("IO option 'file_format' must be a string.");
        }
        std::string fmt = *fmt_ptr;
        std::transform(fmt.begin(), fmt.end(), fmt.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (!fmt.empty() && fmt.front() == '.')
        {
            fmt.erase(0, 1);
        }
        return fmt;
    }
    return get_extension(filepath);
}

inline DynamicMesh read(const std::string& filepath, const IOArgs& args = {})
{
    register_builtin_formats();
    const std::string ext = resolve_format(filepath, args);
    const auto& readers = FormatRegistry::readers();
    const auto it = readers.find(ext);
    if (it == readers.end())
    {
        throw std::runtime_error("No reader registered for extension '" + ext + "' (file: '" + filepath + "').");
    }
    return it->second(filepath, args);
}

template <typename T_INDEX, typename T_COORDS>
inline void write(const Mesh<T_INDEX, T_COORDS>& mesh, const std::string& filepath, const IOArgs& args = {})
{
    register_builtin_formats();
    const std::string ext = resolve_format(filepath, args);
    const auto& writers = FormatRegistry::writers();
    const auto it = writers.find(ext);
    if (it == writers.end())
    {
        throw std::runtime_error("No writer registered for extension '" + ext + "' (file: '" + filepath + "').");
    }

    if constexpr (std::is_same_v<T_INDEX, Dynamic> && std::is_same_v<T_COORDS, Dynamic>)
    {
        it->second(mesh, filepath, args);
    }
    else
    {
        it->second(mesh.to_dynamic(), filepath, args);
    }
}

} // namespace mesh_tools::io
