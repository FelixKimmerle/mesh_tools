#pragma once

#include "mesh.hpp" // Contains your Mesh class
#include <filesystem>
#include <format>
#include <functional>
#include <map>
#include <stdexcept>
#include <string>

namespace mesh_tools::io
{

// Function pointer signatures for reading and writing
template <typename T_INDEX, typename T_COORDS, typename T_DATA = double>
using ReaderFunc = Mesh<T_INDEX, T_COORDS, T_DATA> (*)(const std::filesystem::path&);

template <typename T_INDEX, typename T_COORDS, typename T_DATA = double>
using WriterFunc = void (*)(const Mesh<T_INDEX, T_COORDS, T_DATA>&, const std::filesystem::path&);

// A singleton registry for each combination of Mesh template types
template <typename T_INDEX, typename T_COORDS, typename T_DATA = double> class Registry
{
  public:
    static Registry& get()
    {
        static Registry instance;
        return instance;
    }

    void register_format(const std::string& ext, ReaderFunc<T_INDEX, T_COORDS, T_DATA> reader,
                         WriterFunc<T_INDEX, T_COORDS, T_DATA> writer)
    {
        readers[ext] = reader;
        writers[ext] = writer;
    }

    Mesh<T_INDEX, T_COORDS, T_DATA> read(const std::filesystem::path& path)
    {
        std::string ext = path.extension().string();
        if (readers.contains(ext))
        {
            return readers[ext](path);
        }
        throw std::runtime_error(std::format("No reader registered for extension: '{}'", ext));
    }

    void write(const Mesh<T_INDEX, T_COORDS, T_DATA>& mesh, const std::filesystem::path& path)
    {
        std::string ext = path.extension().string();
        if (writers.contains(ext))
        {
            writers[ext](mesh, path);
            return;
        }
        throw std::runtime_error(std::format("No writer registered for extension: '{}'", ext));
    }

  private:
    std::map<std::string, ReaderFunc<T_INDEX, T_COORDS, T_DATA>> readers;
    std::map<std::string, WriterFunc<T_INDEX, T_COORDS, T_DATA>> writers;
};

// --- Public API ---

template <typename T_INDEX, typename T_COORDS, typename T_DATA = double>
Mesh<T_INDEX, T_COORDS, T_DATA> read(const std::filesystem::path& path)
{
    return Registry<T_INDEX, T_COORDS, T_DATA>::get().read(path);
}

template <typename T_INDEX, typename T_COORDS, typename T_DATA = double>
void write(const Mesh<T_INDEX, T_COORDS, T_DATA>& mesh, const std::filesystem::path& path)
{
    Registry<T_INDEX, T_COORDS, T_DATA>::get().write(mesh, path);
}

} // namespace mesh_tools::io
