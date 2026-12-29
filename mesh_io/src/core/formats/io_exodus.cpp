// Exodus II support built on Sandia's official SEACAS Exodus II C library.
//
// Supports:
//   - Single-mesh read/write (io::read / io::write)
//   - Streaming / random-access time series (TimeSeriesReader / TimeSeriesWriter)
//   - In-memory time series (io::read_time_series / io::write_time_series)
//   - All mesh_io linear element types (SPHERE, BAR2, TRI3, QUAD4, TETRA,
//     PYRAMID, WEDGE, HEX8 + common Exodus aliases on read)
//   - Nodal variables (point_data), element variables with truth table (per-block
//     cell_data), and global variables (field_data)
//   - Vector/multi-component field expansion & grouping (<name>X/Y/Z, <name>_x/y/z,
//     <name>_0/_1/...) and complex field split/merge (<name>_real / <name>_imag)
//   - Optional NetCDF-4 zlib compression (compression_level = 0..9)
#include <formats/io_exodus.hpp>

#include <element_type.hpp>
#include <io_log.hpp>

#include <exodusII.h>

#include <algorithm>
#include <cctype>
#include <complex>
#include <cstdint>
#include <cstring>
#include <format>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

namespace mesh_tools::io::exodus
{

namespace
{

// netCDF and HDF5 (built without thread safety) have state that all files share: one thread at a time, also
// with different files.
std::recursive_mutex& library_mutex()
{
    static std::recursive_mutex mutex;
    return mutex;
}

// ---------------------------------------------------------------------------
// Helpers & error checking
// ---------------------------------------------------------------------------

std::string upper_trimmed(std::string_view sv)
{
    while (!sv.empty() && std::isspace(static_cast<unsigned char>(sv.front())))
    {
        sv.remove_prefix(1);
    }
    while (!sv.empty() && std::isspace(static_cast<unsigned char>(sv.back())))
    {
        sv.remove_suffix(1);
    }
    std::string out(sv);
    std::transform(out.begin(), out.end(), out.begin(),
                   [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
    return out;
}

void check_ex(int status, std::string_view what, const std::string& path)
{
    if (status < 0)
    {
        throw std::runtime_error(std::format("Exodus II error ({}) while {}: '{}'", status, what, path));
    }
}

bool bool_arg(const IOArgs& args, const char* key, bool fallback)
{
    const auto it = args.find(key);
    return it == args.end() ? fallback : std::get<bool>(it->second);
}

int int_arg(const IOArgs& args, const char* key, int fallback)
{
    const auto it = args.find(key);
    return it == args.end() ? fallback : std::get<int>(it->second);
}

double double_arg(const IOArgs& args, const char* key, double fallback)
{
    const auto it = args.find(key);
    if (it == args.end())
    {
        return fallback;
    }
    if (const auto* d = std::get_if<double>(&it->second))
    {
        return *d;
    }
    if (const auto* i = std::get_if<int>(&it->second))
    {
        return static_cast<double>(*i);
    }
    return fallback;
}

std::string string_arg(const IOArgs& args, const char* key, const std::string& fallback)
{
    const auto it = args.find(key);
    return it == args.end() ? fallback : std::get<std::string>(it->second);
}

// ---------------------------------------------------------------------------
// Element type mapping (Exodus II <-> mesh_io)
// ---------------------------------------------------------------------------

std::optional<ElementType> exodus_to_element(std::string_view raw_type, int64_t num_nodes_per_elem)
{
    using namespace elements;
    const std::string t = upper_trimmed(raw_type);

    auto match = [&](ElementType el) -> std::optional<ElementType> {
        if (num_nodes_per_elem == el.num_linear_nodes)
        {
            return el;
        }
        return std::nullopt;
    };

    if (t == "SPHERE" || t == "CIRCLE" || t == "VERTEX" || t == "NODE")
    {
        return match(Point);
    }
    if (t == "BAR" || t == "BAR2" || t == "BEAM" || t == "BEAM2" || t == "TRUSS" || t == "TRUSS2" || t == "EDGE" ||
        t == "EDGE2")
    {
        return match(Line);
    }
    if (t == "TRI" || t == "TRI3" || t == "TRIANGLE" || t == "TRISHELL" || t == "TRISHELL3")
    {
        return match(Triangle);
    }
    if (t == "QUAD" || t == "QUAD4" || t == "SHELL" || t == "SHELL4")
    {
        return match(Quad);
    }
    if (t == "TET" || t == "TET4" || t == "TETRA" || t == "TETRA4")
    {
        return match(Tet);
    }
    if (t == "PYRAMID" || t == "PYRAMID5")
    {
        return match(Pyramid);
    }
    if (t == "WEDGE" || t == "WEDGE6")
    {
        return match(Wedge);
    }
    if (t == "HEX" || t == "HEX8" || t == "HEXAHEDRON")
    {
        return match(Hex);
    }
    return std::nullopt;
}

// Canonical Exodus II element type names recognized by SEACAS, VTK/ParaView, and nschloe/meshio.
const char* element_to_exodus(ElementType el)
{
    using namespace elements;
    if (el == Point)
    {
        return "SPHERE";
    }
    if (el == Line)
    {
        return "BAR2";
    }
    if (el == Triangle)
    {
        return "TRI3";
    }
    if (el == Quad)
    {
        return "QUAD4";
    }
    if (el == Tet)
    {
        return "TETRA";
    }
    if (el == Pyramid)
    {
        return "PYRAMID";
    }
    if (el == Wedge)
    {
        return "WEDGE";
    }
    if (el == Hex)
    {
        return "HEX8";
    }
    throw std::runtime_error(std::format("Unsupported ElementType for Exodus II export: {}", el.get_friendly_name()));
}

// ---------------------------------------------------------------------------
// Variable name grouping & expansion (vectors, multi-component, complex)
// ---------------------------------------------------------------------------

// Converts a scalar/vector/complex Field into one or more named double scalar
// arrays ready for Exodus II.
struct ScalarVar
{
    std::string name;
    std::vector<double> values;
};

// Component naming for multi-component fields:
//   3 components -> <base>X, <base>Y, <base>Z  (grouped automatically by VTK/ParaView & meshio)
//   other (>1)   -> <base>_0, <base>_1, ...
std::string component_var_name(const std::string& base, size_t comp, size_t num_components)
{
    if (num_components == 1)
    {
        return base;
    }
    if (num_components == 3)
    {
        static constexpr char xyz[3] = {'X', 'Y', 'Z'};
        return base + xyz[comp];
    }
    return base + "_" + std::to_string(comp);
}

void expand_field_to_scalars(const std::string& name, const Field& field, size_t expected_tuples,
                             std::vector<ScalarVar>& out)
{
    const size_t k = std::max<size_t>(field.num_components, 1);
    const auto* cplx = std::get_if<std::vector<std::complex<double>>>(&field.data);
    if (cplx)
    {
        if (expected_tuples > 0 && cplx->size() != expected_tuples * k)
        {
            throw std::runtime_error(std::format("Exodus field '{}' has {} values, expected {} ({} x {}).", name,
                                                 cplx->size(), expected_tuples * k, expected_tuples, k));
        }
        const size_t n = cplx->size() / k;
        for (size_t c = 0; c < k; ++c)
        {
            ScalarVar re{component_var_name(name + "_real", c, k), std::vector<double>(n)};
            ScalarVar im{component_var_name(name + "_imag", c, k), std::vector<double>(n)};
            for (size_t i = 0; i < n; ++i)
            {
                re.values[i] = (*cplx)[i * k + c].real();
                im.values[i] = (*cplx)[i * k + c].imag();
            }
            out.push_back(std::move(re));
            out.push_back(std::move(im));
        }
        return;
    }

    std::visit(
        [&](const auto& vec) {
            using T = typename std::decay_t<decltype(vec)>::value_type;
            if constexpr (!std::is_arithmetic_v<T>)
            {
                return;
            }
            else
            {
                if (expected_tuples > 0 && vec.size() != expected_tuples * k)
                {
                    throw std::runtime_error(std::format("Exodus field '{}' has {} values, expected {} ({} x {}).",
                                                         name, vec.size(), expected_tuples * k, expected_tuples, k));
                }
                const size_t n = vec.size() / k;
                for (size_t c = 0; c < k; ++c)
                {
                    ScalarVar sv{component_var_name(name, c, k), std::vector<double>(n)};
                    for (size_t i = 0; i < n; ++i)
                    {
                        sv.values[i] = static_cast<double>(vec[i * k + c]);
                    }
                    out.push_back(std::move(sv));
                }
            }
        },
        field.data);
}

// Re-groups Exodus scalar variables back into mesh_io Fields:
//   - <base>X / <base>Y / <base>Z  (or <base>_x / <base>_y / <base>_z, <base>_X / _Y / _Z) -> 3-component vector
//   - <base>_0 / <base>_1 / ... (2+ consecutive indices) -> k-component field
//   - everything else -> 1-component scalar field
std::unordered_map<std::string, Field> group_scalar_vars(const std::vector<std::string>& names,
                                                         const std::vector<std::vector<double>>& values,
                                                         bool group_vectors)
{
    std::unordered_map<std::string, Field> fields;
    if (names.empty())
    {
        return fields;
    }

    if (!group_vectors)
    {
        for (size_t i = 0; i < names.size(); ++i)
        {
            fields[names[i]] = Field{names[i], 1, DataVariant{values[i]}};
        }
        return fields;
    }

    std::unordered_map<std::string, size_t> name_to_idx;
    for (size_t i = 0; i < names.size(); ++i)
    {
        name_to_idx[names[i]] = i;
    }

    std::vector<bool> used(names.size(), false);

    auto interleave = [&](const std::string& base, const std::vector<size_t>& indices) {
        const size_t k = indices.size();
        const size_t n = values[indices[0]].size();
        std::vector<double> flat(n * k);
        for (size_t c = 0; c < k; ++c)
        {
            const auto& src = values[indices[c]];
            for (size_t i = 0; i < n; ++i)
            {
                flat[i * k + c] = src[i];
            }
            used[indices[c]] = true;
        }
        fields[base] = Field{base, k, DataVariant{std::move(flat)}};
    };

    // Pass 1: group vector / multi-component sets first so variable order
    // (e.g. velY before velX or u_1 before u_0) never breaks grouping.
    for (size_t i = 0; i < names.size(); ++i)
    {
        if (used[i])
        {
            continue;
        }
        const std::string& nm = names[i];

        // 1. <base>_x / _y / _z or <base>_X / _Y / _Z
        if (nm.size() > 2 && (nm.ends_with("_x") || nm.ends_with("_X")))
        {
            const std::string base = nm.substr(0, nm.size() - 2);
            const bool upper = nm.back() == 'X';
            auto iy = name_to_idx.find(base + (upper ? "_Y" : "_y"));
            auto iz = name_to_idx.find(base + (upper ? "_Z" : "_z"));
            if (iy != name_to_idx.end() && iz != name_to_idx.end() && !used[iy->second] && !used[iz->second])
            {
                interleave(base, {i, iy->second, iz->second});
                continue;
            }
        }

        // 2. <base>X / <base>Y / <base>Z (meshio & ParaView convention)
        if (nm.size() > 1 && nm.back() == 'X')
        {
            const std::string base = nm.substr(0, nm.size() - 1);
            auto iy = name_to_idx.find(base + "Y");
            auto iz = name_to_idx.find(base + "Z");
            if (iy != name_to_idx.end() && iz != name_to_idx.end() && !used[iy->second] && !used[iz->second])
            {
                interleave(base, {i, iy->second, iz->second});
                continue;
            }
        }

        // 3. <base>_0, <base>_1, ..., <base>_{k-1} (only if at least _0 and _1 exist)
        if (nm.size() > 2 && nm.ends_with("_0"))
        {
            const std::string base = nm.substr(0, nm.size() - 2);
            std::vector<size_t> comp_indices = {i};
            for (size_t c = 1;; ++c)
            {
                auto it = name_to_idx.find(base + "_" + std::to_string(c));
                if (it == name_to_idx.end() || used[it->second])
                {
                    break;
                }
                comp_indices.push_back(it->second);
            }
            if (comp_indices.size() >= 2)
            {
                interleave(base, comp_indices);
                continue;
            }
        }
    }

    // Pass 2: remaining ungrouped variables become standalone scalar fields.
    for (size_t i = 0; i < names.size(); ++i)
    {
        if (!used[i])
        {
            used[i] = true;
            fields[names[i]] = Field{names[i], 1, DataVariant{values[i]}};
        }
    }
    return fields;
}

void silence_exodus_stderr()
{
    static std::once_flag once;
    std::call_once(once, [] { ex_opts(0); });
}

std::vector<std::string> read_exodus_names(int exoid, ex_entity_type type, size_t count, size_t max_name_len,
                                           const std::string& path, bool is_var_names)
{
    if (count == 0)
    {
        return {};
    }
    const size_t stride = std::max<size_t>(max_name_len, 32) + 1;
    std::vector<char> storage(count * stride, '\0');
    std::vector<char*> ptrs(count);
    for (size_t i = 0; i < count; ++i)
    {
        ptrs[i] = storage.data() + i * stride;
    }

    const int status = is_var_names ? ex_get_variable_names(exoid, type, static_cast<int>(count), ptrs.data())
                                    : ex_get_names(exoid, type, ptrs.data());
    check_ex(status, is_var_names ? "reading variable names" : "reading entity names", path);

    std::vector<std::string> out;
    out.reserve(count);
    for (size_t i = 0; i < count; ++i)
    {
        out.emplace_back(ptrs[i]);
    }
    return out;
}

// ---------------------------------------------------------------------------
// ExodusTimeSeriesReader
// ---------------------------------------------------------------------------

class ExodusTimeSeriesReader final : public TimeSeriesReader
{
  public:
    ExodusTimeSeriesReader(std::string path, const IOArgs& args)
        : m_path(std::move(path)), m_skip_unsupported(bool_arg(args, "skip_unsupported_cells", false)),
          m_merge_complex(bool_arg(args, "merge_complex", false)),
          m_group_vectors(bool_arg(args, "group_vectors", true))
    {
        const std::lock_guard lock(library_mutex());
        silence_exodus_stderr();

        int comp_ws = static_cast<int>(sizeof(double));
        int io_ws = 0;
        float version = 0.0f;
        m_exoid = ex_open(m_path.c_str(), EX_READ | EX_ALL_INT64_API, &comp_ws, &io_ws, &version);
        if (m_exoid < 0)
        {
            throw std::runtime_error(std::format("Cannot open Exodus II file: '{}'", m_path));
        }

        try
        {
            load_metadata_and_geometry();
        }
        catch (...)
        {
            close();
            throw;
        }
    }

    ~ExodusTimeSeriesReader() override
    {
        close();
    }

    const DynamicMesh& mesh() const override
    {
        return m_mesh;
    }

    size_t num_steps() const override
    {
        return m_times.size();
    }

    const std::vector<double>& times() const override
    {
        return m_times;
    }

    TimeStep read_step(size_t step_index) const override
    {
        const std::lock_guard lock(library_mutex());
        if (m_exoid < 0)
        {
            throw std::runtime_error("ExodusTimeSeriesReader is closed.");
        }
        if (step_index >= m_times.size())
        {
            throw std::out_of_range(std::format("Exodus time step {} out of range (file has {} steps): '{}'",
                                                step_index, m_times.size(), m_path));
        }

        const int ts_1based = static_cast<int>(step_index + 1);
        TimeStep step;
        step.time = m_times[step_index];

        // 1. Nodal variables -> point_data
        if (!m_nodal_var_names.empty() && m_num_nodes > 0)
        {
            std::vector<std::vector<double>> raw(m_nodal_var_names.size(),
                                                 std::vector<double>(static_cast<size_t>(m_num_nodes)));
            for (size_t v = 0; v < m_nodal_var_names.size(); ++v)
            {
                const int status =
                    ex_get_var(m_exoid, ts_1based, EX_NODAL, static_cast<int>(v + 1), 1, m_num_nodes, raw[v].data());
                check_ex(status, std::format("reading nodal variable '{}'", m_nodal_var_names[v]), m_path);
                if (status > 0)
                {
                    // Fallback for writers (such as nschloe/meshio) that omit file_size=1
                    // while storing nodal variables in separate vals_nod_var<k> arrays.
                    int varid = -1;
                    const std::string nc_name = "vals_nod_var" + std::to_string(v + 1);
                    if (nc_inq_varid(m_exoid, nc_name.c_str(), &varid) == NC_NOERR)
                    {
                        const size_t start[2] = {step_index, 0};
                        const size_t count[2] = {1, static_cast<size_t>(m_num_nodes)};
                        if (nc_get_vara_double(m_exoid, varid, start, count, raw[v].data()) != NC_NOERR)
                        {
                            throw std::runtime_error(
                                std::format("Exodus II error reading fallback '{}': '{}'", nc_name, m_path));
                        }
                    }
                }
            }
            step.point_data = group_scalar_vars(m_nodal_var_names, raw, m_group_vectors);
        }

        // 2. Element variables -> per-block cell_data (respecting truth table)
        step.cell_data.resize(m_kept_blocks.size());
        if (!m_elem_var_names.empty())
        {
            const size_t nvars = m_elem_var_names.size();
            for (size_t kb = 0; kb < m_kept_blocks.size(); ++kb)
            {
                const BlockInfo& blk = m_kept_blocks[kb];
                if (blk.num_elem == 0)
                {
                    continue;
                }
                std::vector<std::string> present_names;
                std::vector<std::vector<double>> present_vals;
                for (size_t v = 0; v < nvars; ++v)
                {
                    if (!m_truth_table.empty() && m_truth_table[blk.file_index * nvars + v] == 0)
                    {
                        continue;
                    }
                    std::vector<double> vals(static_cast<size_t>(blk.num_elem));
                    check_ex(ex_get_var(m_exoid, ts_1based, EX_ELEM_BLOCK, static_cast<int>(v + 1), blk.id,
                                        blk.num_elem, vals.data()),
                             std::format("reading element variable '{}' for block {}", m_elem_var_names[v], blk.id),
                             m_path);
                    present_names.push_back(m_elem_var_names[v]);
                    present_vals.push_back(std::move(vals));
                }
                step.cell_data[kb] = group_scalar_vars(present_names, present_vals, m_group_vectors);
            }
        }

        // 3. Global variables -> field_data
        if (!m_global_var_names.empty())
        {
            std::vector<double> gvals(m_global_var_names.size());
            check_ex(ex_get_var(m_exoid, ts_1based, EX_GLOBAL, 1, 1, static_cast<int64_t>(gvals.size()), gvals.data()),
                     "reading global variables", m_path);
            std::vector<std::vector<double>> per_var(gvals.size());
            for (size_t v = 0; v < gvals.size(); ++v)
            {
                per_var[v] = {gvals[v]};
            }
            step.field_data = group_scalar_vars(m_global_var_names, per_var, m_group_vectors);
        }

        if (m_merge_complex)
        {
            step.merge_complex();
        }

        return step;
    }

    void close() override
    {
        const std::lock_guard lock(library_mutex());
        if (m_exoid >= 0)
        {
            ex_close(m_exoid);
            m_exoid = -1;
        }
    }

  private:
    struct BlockInfo
    {
        int64_t id = 0;
        size_t file_index = 0; // 0-based index among all file blocks (for truth table lookup)
        int64_t num_elem = 0;
    };

    void load_metadata_and_geometry()
    {
        ex_init_params params{};
        check_ex(ex_get_init_ext(m_exoid, &params), "reading Exodus header", m_path);
        m_num_nodes = params.num_nodes;

        int64_t max_name_len = ex_inquire_int(m_exoid, EX_INQ_DB_MAX_USED_NAME_LENGTH);
        if (max_name_len < 32)
        {
            max_name_len = ex_inquire_int(m_exoid, EX_INQ_MAX_READ_NAME_LENGTH);
        }
        if (max_name_len < 32)
        {
            max_name_len = 32;
        }

        // Coordinates -> interleaved 3D (x, y, z)
        std::vector<double> x(static_cast<size_t>(params.num_nodes), 0.0);
        std::vector<double> y(static_cast<size_t>(params.num_nodes), 0.0);
        std::vector<double> z(static_cast<size_t>(params.num_nodes), 0.0);
        if (params.num_nodes > 0)
        {
            check_ex(ex_get_coord(m_exoid, params.num_dim >= 1 ? x.data() : nullptr,
                                  params.num_dim >= 2 ? y.data() : nullptr, params.num_dim >= 3 ? z.data() : nullptr),
                     "reading coordinates", m_path);
        }
        std::vector<double> interleaved(static_cast<size_t>(params.num_nodes) * 3);
        for (size_t i = 0; i < static_cast<size_t>(params.num_nodes); ++i)
        {
            interleaved[3 * i + 0] = x[i];
            interleaved[3 * i + 1] = y[i];
            interleaved[3 * i + 2] = z[i];
        }
        m_mesh.points = CoordsVariant{std::move(interleaved)};

        // Element blocks
        m_num_file_blocks = static_cast<size_t>(params.num_elem_blk);
        if (m_num_file_blocks > 0)
        {
            std::vector<int64_t> blk_ids(m_num_file_blocks);
            check_ex(ex_get_ids(m_exoid, EX_ELEM_BLOCK, blk_ids.data()), "reading element block IDs", m_path);
            const std::vector<std::string> blk_names = read_exodus_names(
                m_exoid, EX_ELEM_BLOCK, m_num_file_blocks, static_cast<size_t>(max_name_len), m_path, false);

            for (size_t b = 0; b < m_num_file_blocks; ++b)
            {
                char elem_type_buf[MAX_STR_LENGTH + 1] = {};
                int64_t num_elem = 0, num_nodes_per_elem = 0, num_edges = 0, num_faces = 0, num_attr = 0;
                check_ex(ex_get_block(m_exoid, EX_ELEM_BLOCK, blk_ids[b], elem_type_buf, &num_elem, &num_nodes_per_elem,
                                      &num_edges, &num_faces, &num_attr),
                         std::format("reading element block {}", blk_ids[b]), m_path);

                const std::optional<ElementType> el_type = exodus_to_element(elem_type_buf, num_nodes_per_elem);
                if (!el_type)
                {
                    if (!m_skip_unsupported)
                    {
                        throw std::runtime_error(
                            std::format("Unsupported Exodus II element type '{}' ({} nodes) in block {}. Pass "
                                        "skip_unsupported_cells=true to ignore unsupported blocks.",
                                        elem_type_buf, num_nodes_per_elem, blk_ids[b]));
                    }
                    io_log.warning("{}: skipped element block {} of unsupported type '{}' ({} nodes).", m_path,
                                   blk_ids[b], elem_type_buf, num_nodes_per_elem);
                    continue;
                }

                std::vector<int64_t> raw_conn(static_cast<size_t>(num_elem * num_nodes_per_elem));
                if (num_elem > 0)
                {
                    check_ex(ex_get_conn(m_exoid, EX_ELEM_BLOCK, blk_ids[b], raw_conn.data(), nullptr, nullptr),
                             std::format("reading connectivity for block {}", blk_ids[b]), m_path);
                }

                // Validate 1-based node IDs and convert to 0-based mesh_io prism order.
                for (int64_t nid : raw_conn)
                {
                    if (nid < 1 || nid > m_num_nodes)
                    {
                        throw std::runtime_error(
                            std::format("Exodus block {} contains out-of-range node id {} (num_nodes = {}): '{}'",
                                        blk_ids[b], nid, m_num_nodes, m_path));
                    }
                }
                const size_t npe = static_cast<size_t>(num_nodes_per_elem);
                std::vector<int64_t> conn;
                if (needs_vtk_reorder(*el_type))
                {
                    conn.resize(raw_conn.size());
                    const auto perm = from_vtk_order(*el_type);
                    for (size_t e = 0; e < static_cast<size_t>(num_elem); ++e)
                    {
                        for (size_t k = 0; k < npe; ++k)
                        {
                            conn[e * npe + k] = raw_conn[e * npe + static_cast<size_t>(perm[k])] - 1;
                        }
                    }
                }
                else
                {
                    for (int64_t& nid : raw_conn)
                    {
                        --nid;
                    }
                    conn = std::move(raw_conn);
                }

                DynamicMesh::CellBlock cb;
                cb.name = !blk_names[b].empty() ? blk_names[b]
                                                : std::format("{}_block_{}", el_type->get_friendly_name(), blk_ids[b]);
                cb.element_type = *el_type;
                cb.connectivity = IndexVariant{std::move(conn)};
                m_mesh.cell_blocks.push_back(std::move(cb));
                m_kept_blocks.push_back(BlockInfo{blk_ids[b], b, num_elem});
            }
        }

        // Variable metadata
        int num_nodal_vars = 0, num_elem_vars = 0, num_global_vars = 0;
        check_ex(ex_get_variable_param(m_exoid, EX_NODAL, &num_nodal_vars), "reading nodal var count", m_path);
        check_ex(ex_get_variable_param(m_exoid, EX_ELEM_BLOCK, &num_elem_vars), "reading elem var count", m_path);
        check_ex(ex_get_variable_param(m_exoid, EX_GLOBAL, &num_global_vars), "reading global var count", m_path);

        m_nodal_var_names = read_exodus_names(m_exoid, EX_NODAL, static_cast<size_t>(num_nodal_vars),
                                              static_cast<size_t>(max_name_len), m_path, true);
        m_elem_var_names = read_exodus_names(m_exoid, EX_ELEM_BLOCK, static_cast<size_t>(num_elem_vars),
                                             static_cast<size_t>(max_name_len), m_path, true);
        m_global_var_names = read_exodus_names(m_exoid, EX_GLOBAL, static_cast<size_t>(num_global_vars),
                                               static_cast<size_t>(max_name_len), m_path, true);

        if (m_num_file_blocks > 0 && num_elem_vars > 0)
        {
            m_truth_table.resize(m_num_file_blocks * static_cast<size_t>(num_elem_vars), 1);
            check_ex(ex_get_truth_table(m_exoid, EX_ELEM_BLOCK, static_cast<int>(m_num_file_blocks), num_elem_vars,
                                        m_truth_table.data()),
                     "reading element truth table", m_path);
        }

        // Time steps
        const int64_t nsteps = ex_inquire_int(m_exoid, EX_INQ_TIME);
        if (nsteps > 0)
        {
            m_times.resize(static_cast<size_t>(nsteps));
            check_ex(ex_get_all_times(m_exoid, m_times.data()), "reading time values", m_path);
        }
    }

    std::string m_path;
    bool m_skip_unsupported = false;
    bool m_merge_complex = false;
    bool m_group_vectors = true;

    int m_exoid = -1;
    int64_t m_num_nodes = 0;
    size_t m_num_file_blocks = 0;

    DynamicMesh m_mesh;
    std::vector<BlockInfo> m_kept_blocks;
    std::vector<std::string> m_nodal_var_names;
    std::vector<std::string> m_elem_var_names;
    std::vector<std::string> m_global_var_names;
    std::vector<int> m_truth_table;
    std::vector<double> m_times;
};

// ---------------------------------------------------------------------------
// ExodusTimeSeriesWriter
// ---------------------------------------------------------------------------

class ExodusTimeSeriesWriter final : public TimeSeriesWriter
{
  public:
    ExodusTimeSeriesWriter(std::string path, const IOArgs& args)
        : m_path(std::move(path)), m_title(string_arg(args, "title", "mesh_io")),
          m_compression_level(int_arg(args, "compression_level", 0))
    {
        if (arg_as<bool>(args, "compress", false) && m_compression_level == 0)
        {
            m_compression_level = 1;
        }
        silence_exodus_stderr();
    }

    ~ExodusTimeSeriesWriter() override
    {
        try
        {
            close();
        }
        catch (...)
        {
        }
    }

    void write_mesh(const DynamicMesh& mesh) override
    {
        const std::lock_guard lock(library_mutex());
        if (m_mesh_written)
        {
            throw std::runtime_error("ExodusTimeSeriesWriter::write_mesh() was already called.");
        }

        // Match file float precision to points precision (float32 -> 4, float64 -> 8).
        int comp_ws = static_cast<int>(sizeof(double));
        int io_ws = std::holds_alternative<std::vector<float>>(mesh.points) ? 4 : 8;

        const int cmode = EX_CLOBBER | EX_NETCDF4 | EX_ALL_INT64_API;
        m_exoid = ex_create(m_path.c_str(), cmode, &comp_ws, &io_ws);
        if (m_exoid < 0)
        {
            throw std::runtime_error(std::format("Cannot create Exodus II file: '{}'", m_path));
        }

        if (m_compression_level > 0)
        {
            ex_set_option(m_exoid, EX_OPT_COMPRESSION_LEVEL, m_compression_level);
            ex_set_option(m_exoid, EX_OPT_COMPRESSION_SHUFFLE, 1);
        }

        // Allow long variable / block names without legacy 32-char truncation.
        ex_set_max_name_length(m_exoid, 128);

        m_num_nodes = static_cast<int64_t>(std::visit([](const auto& v) { return v.size() / 3; }, mesh.points));
        int64_t total_elems = 0;
        m_block_sizes.clear();
        m_block_sizes.reserve(mesh.cell_blocks.size());
        for (const auto& blk : mesh.cell_blocks)
        {
            const size_t npe = std::max<size_t>(blk.element_type.num_linear_nodes, 1);
            const int64_t n =
                static_cast<int64_t>(std::visit([](const auto& v) { return v.size(); }, blk.connectivity) / npe);
            m_block_sizes.push_back(n);
            total_elems += n;
        }

        ex_init_params params{};
        std::strncpy(params.title, m_title.c_str(), MAX_LINE_LENGTH);
        params.title[MAX_LINE_LENGTH] = '\0';
        params.num_dim = 3;
        params.num_nodes = m_num_nodes;
        params.num_elem = total_elems;
        params.num_elem_blk = static_cast<int64_t>(mesh.cell_blocks.size());
        check_ex(ex_put_init_ext(m_exoid, &params), "writing Exodus header", m_path);

        const char* coord_names[3] = {"X", "Y", "Z"};
        check_ex(ex_put_coord_names(m_exoid, const_cast<char**>(coord_names)), "writing coordinate names", m_path);

        // Coordinates (de-interleave into x, y, z)
        if (m_num_nodes > 0)
        {
            std::vector<double> x(static_cast<size_t>(m_num_nodes));
            std::vector<double> y(static_cast<size_t>(m_num_nodes));
            std::vector<double> z(static_cast<size_t>(m_num_nodes));
            std::visit(
                [&](const auto& pts) {
                    for (size_t i = 0; i < static_cast<size_t>(m_num_nodes); ++i)
                    {
                        x[i] = static_cast<double>(pts[3 * i + 0]);
                        y[i] = static_cast<double>(pts[3 * i + 1]);
                        z[i] = static_cast<double>(pts[3 * i + 2]);
                    }
                },
                mesh.points);
            check_ex(ex_put_coord(m_exoid, x.data(), y.data(), z.data()), "writing coordinates", m_path);
        }

        // Element blocks
        std::vector<std::string> blk_names;
        blk_names.reserve(mesh.cell_blocks.size());
        for (size_t b = 0; b < mesh.cell_blocks.size(); ++b)
        {
            const auto& blk = mesh.cell_blocks[b];
            const int64_t blk_id = static_cast<int64_t>(b + 1);
            const char* ex_type = element_to_exodus(blk.element_type);
            const int64_t npe = blk.element_type.num_linear_nodes;
            const int64_t n_elem = m_block_sizes[b];

            check_ex(ex_put_block(m_exoid, EX_ELEM_BLOCK, blk_id, ex_type, n_elem, npe, 0, 0, 0),
                     std::format("writing element block {}", blk_id), m_path);

            if (n_elem > 0)
            {
                std::vector<int64_t> conn(static_cast<size_t>(n_elem * npe));
                const bool reorder = needs_vtk_reorder(blk.element_type);
                const auto perm = to_vtk_order(blk.element_type);
                std::visit(
                    [&](const auto& src) {
                        const size_t unpe = static_cast<size_t>(npe);
                        if (reorder)
                        {
                            for (size_t e = 0; e < static_cast<size_t>(n_elem); ++e)
                            {
                                for (size_t k = 0; k < unpe; ++k)
                                {
                                    conn[e * unpe + k] =
                                        static_cast<int64_t>(src[e * unpe + static_cast<size_t>(perm[k])]) + 1;
                                }
                            }
                        }
                        else
                        {
                            for (size_t i = 0; i < conn.size(); ++i)
                            {
                                conn[i] = static_cast<int64_t>(src[i]) + 1;
                            }
                        }
                    },
                    blk.connectivity);
                check_ex(ex_put_conn(m_exoid, EX_ELEM_BLOCK, blk_id, conn.data(), nullptr, nullptr),
                         std::format("writing connectivity for block {}", blk_id), m_path);
            }

            blk_names.push_back(!blk.name.empty()
                                    ? blk.name
                                    : std::format("{}_block_{}", blk.element_type.get_friendly_name(), blk_id));
        }

        if (!blk_names.empty())
        {
            std::vector<char*> ptrs;
            ptrs.reserve(blk_names.size());
            for (auto& s : blk_names)
            {
                ptrs.push_back(s.data());
            }
            check_ex(ex_put_names(m_exoid, EX_ELEM_BLOCK, ptrs.data()), "writing block names", m_path);
        }

        m_mesh_written = true;
    }

    void write_step(const TimeStep& step) override
    {
        const std::lock_guard lock(library_mutex());
        if (!m_mesh_written || m_exoid < 0)
        {
            throw std::runtime_error("ExodusTimeSeriesWriter: call write_mesh() before write_step().");
        }

        // Expand step fields into flat scalar variables (deterministic sorted order by field name).
        auto expand_map = [](const std::unordered_map<std::string, Field>& map, size_t expected_tuples) {
            std::vector<std::string> keys;
            keys.reserve(map.size());
            for (const auto& [k, _] : map)
            {
                keys.push_back(k);
            }
            std::sort(keys.begin(), keys.end());
            std::vector<ScalarVar> vars;
            for (const auto& k : keys)
            {
                expand_field_to_scalars(k, map.at(k), expected_tuples, vars);
            }
            return vars;
        };

        const std::vector<ScalarVar> nodal_vars = expand_map(step.point_data, static_cast<size_t>(m_num_nodes));

        // Element variables per block
        const size_t nblk = m_block_sizes.size();
        std::vector<std::unordered_map<std::string, std::vector<double>>> blk_vars(nblk);
        std::set<std::string> all_elem_var_names;
        for (size_t b = 0; b < std::min(nblk, step.cell_data.size()); ++b)
        {
            auto vars = expand_map(step.cell_data[b], static_cast<size_t>(m_block_sizes[b]));
            for (auto& sv : vars)
            {
                all_elem_var_names.insert(sv.name);
                blk_vars[b][sv.name] = std::move(sv.values);
            }
        }

        // Global variables (flatten each field_data entry into 1 or more global scalars)
        std::vector<ScalarVar> global_vars;
        {
            std::vector<std::string> keys;
            keys.reserve(step.field_data.size());
            for (const auto& [k, _] : step.field_data)
            {
                keys.push_back(k);
            }
            std::sort(keys.begin(), keys.end());
            for (const auto& k : keys)
            {
                const Field& f = step.field_data.at(k);
                std::vector<ScalarVar> expanded;
                expand_field_to_scalars(k, f, 0, expanded);
                for (auto& sv : expanded)
                {
                    if (sv.values.size() == 1)
                    {
                        global_vars.push_back(std::move(sv));
                    }
                    else
                    {
                        for (size_t i = 0; i < sv.values.size(); ++i)
                        {
                            global_vars.push_back(ScalarVar{sv.name + "_" + std::to_string(i), {sv.values[i]}});
                        }
                    }
                }
            }
        }

        // Define variable schemas on the first step
        if (!m_vars_defined)
        {
            define_variables(nodal_vars, all_elem_var_names, blk_vars, global_vars);
            m_vars_defined = true;
        }

        const size_t next_step = m_step_count;
        // Validate all schema variables BEFORE touching the file or incrementing m_step_count.
        std::unordered_map<std::string, const std::vector<double>*> nodal_lookup;
        for (const auto& sv : nodal_vars)
        {
            nodal_lookup[sv.name] = &sv.values;
        }
        for (const auto& name : m_nodal_schema)
        {
            if (!nodal_lookup.contains(name))
            {
                throw std::runtime_error(
                    std::format("Exodus step {} is missing nodal variable '{}'.", next_step, name));
            }
        }
        if (!m_elem_schema.empty())
        {
            const size_t nvars = m_elem_schema.size();
            for (size_t b = 0; b < nblk; ++b)
            {
                if (m_block_sizes[b] == 0)
                {
                    continue;
                }
                for (size_t v = 0; v < nvars; ++v)
                {
                    if (m_truth_table[b * nvars + v] != 0 && !blk_vars[b].contains(m_elem_schema[v]))
                    {
                        throw std::runtime_error(
                            std::format("Exodus step {} block {} is missing element variable '{}'.", next_step, b,
                                        m_elem_schema[v]));
                    }
                }
            }
        }
        std::vector<double> gvals(m_global_schema.size());
        if (!m_global_schema.empty())
        {
            std::unordered_map<std::string, double> global_lookup;
            for (const auto& sv : global_vars)
            {
                global_lookup[sv.name] = sv.values[0];
            }
            for (size_t v = 0; v < m_global_schema.size(); ++v)
            {
                auto it = global_lookup.find(m_global_schema[v]);
                if (it == global_lookup.end())
                {
                    throw std::runtime_error(
                        std::format("Exodus step {} is missing global variable '{}'.", next_step, m_global_schema[v]));
                }
                gvals[v] = it->second;
            }
        }

        const int ts_1based = static_cast<int>(next_step + 1);
        const double t = step.time;
        check_ex(ex_put_time(m_exoid, ts_1based, &t), std::format("writing time step {}", ts_1based), m_path);
        m_step_count = next_step + 1;

        if (!m_nodal_schema.empty() && m_num_nodes > 0)
        {
            for (size_t v = 0; v < m_nodal_schema.size(); ++v)
            {
                check_ex(ex_put_var(m_exoid, ts_1based, EX_NODAL, static_cast<int>(v + 1), 1, m_num_nodes,
                                    nodal_lookup.at(m_nodal_schema[v])->data()),
                         std::format("writing nodal variable '{}'", m_nodal_schema[v]), m_path);
            }
        }

        if (!m_elem_schema.empty())
        {
            const size_t nvars = m_elem_schema.size();
            for (size_t b = 0; b < nblk; ++b)
            {
                if (m_block_sizes[b] == 0)
                {
                    continue;
                }
                for (size_t v = 0; v < nvars; ++v)
                {
                    if (m_truth_table[b * nvars + v] == 0)
                    {
                        continue;
                    }
                    check_ex(ex_put_var(m_exoid, ts_1based, EX_ELEM_BLOCK, static_cast<int>(v + 1),
                                        static_cast<int64_t>(b + 1), m_block_sizes[b],
                                        blk_vars[b].at(m_elem_schema[v]).data()),
                             std::format("writing element variable '{}' for block {}", m_elem_schema[v], b + 1),
                             m_path);
                }
            }
        }

        if (!m_global_schema.empty())
        {
            check_ex(ex_put_var(m_exoid, ts_1based, EX_GLOBAL, 1, 1, static_cast<int64_t>(gvals.size()), gvals.data()),
                     "writing global variables", m_path);
        }
    }

    void close() override
    {
        const std::lock_guard lock(library_mutex());
        if (m_exoid >= 0)
        {
            const int id = m_exoid;
            m_exoid = -1;
            check_ex(ex_close(id), "closing Exodus II file", m_path);
        }
    }

  private:
    void define_variables(const std::vector<ScalarVar>& nodal_vars, const std::set<std::string>& elem_var_set,
                          const std::vector<std::unordered_map<std::string, std::vector<double>>>& blk_vars,
                          const std::vector<ScalarVar>& global_vars)
    {
        auto put_var_names = [&](ex_entity_type type, const std::vector<std::string>& names, const char* label) {
            if (names.empty())
            {
                return;
            }
            check_ex(ex_put_variable_param(m_exoid, type, static_cast<int>(names.size())),
                     std::format("setting {} variable count", label), m_path);
            std::vector<std::string> copy = names;
            std::vector<char*> ptrs;
            ptrs.reserve(copy.size());
            for (auto& s : copy)
            {
                ptrs.push_back(s.data());
            }
            check_ex(ex_put_variable_names(m_exoid, type, static_cast<int>(ptrs.size()), ptrs.data()),
                     std::format("writing {} variable names", label), m_path);
        };

        m_nodal_schema.clear();
        for (const auto& sv : nodal_vars)
        {
            m_nodal_schema.push_back(sv.name);
        }
        put_var_names(EX_NODAL, m_nodal_schema, "nodal");

        m_elem_schema.assign(elem_var_set.begin(), elem_var_set.end());
        if (!m_elem_schema.empty())
        {
            put_var_names(EX_ELEM_BLOCK, m_elem_schema, "element");
            const size_t nblk = m_block_sizes.size();
            const size_t nvars = m_elem_schema.size();
            m_truth_table.assign(nblk * nvars, 0);
            for (size_t b = 0; b < nblk; ++b)
            {
                for (size_t v = 0; v < nvars; ++v)
                {
                    if (blk_vars[b].contains(m_elem_schema[v]))
                    {
                        m_truth_table[b * nvars + v] = 1;
                    }
                }
            }
            check_ex(ex_put_truth_table(m_exoid, EX_ELEM_BLOCK, static_cast<int>(nblk), static_cast<int>(nvars),
                                        m_truth_table.data()),
                     "writing element truth table", m_path);
        }

        m_global_schema.clear();
        for (const auto& sv : global_vars)
        {
            m_global_schema.push_back(sv.name);
        }
        put_var_names(EX_GLOBAL, m_global_schema, "global");
    }

    std::string m_path;
    std::string m_title;
    int m_compression_level = 0;

    int m_exoid = -1;
    bool m_mesh_written = false;
    bool m_vars_defined = false;
    int64_t m_num_nodes = 0;
    std::vector<int64_t> m_block_sizes;
    size_t m_step_count = 0;

    std::vector<std::string> m_nodal_schema;
    std::vector<std::string> m_elem_schema;
    std::vector<std::string> m_global_schema;
    std::vector<int> m_truth_table;
};

} // namespace

// ---------------------------------------------------------------------------
// Public entry points
// ---------------------------------------------------------------------------

std::unique_ptr<TimeSeriesReader> open_exodus_reader(const std::string& filepath, const IOArgs& args)
{
    return std::make_unique<ExodusTimeSeriesReader>(filepath, args);
}

std::unique_ptr<TimeSeriesWriter> open_exodus_writer(const std::string& filepath, const IOArgs& args)
{
    return std::make_unique<ExodusTimeSeriesWriter>(filepath, args);
}

DynamicMesh read_exodus(const std::string& filepath, const IOArgs& args)
{
    auto reader = open_exodus_reader(filepath, args);
    DynamicMesh mesh = reader->mesh();
    const size_t nsteps = reader->num_steps();
    if (nsteps > 0)
    {
        int requested = int_arg(args, "step", 0);
        if (requested < 0)
        {
            requested = static_cast<int>(nsteps) + requested;
        }
        if (requested < 0 || static_cast<size_t>(requested) >= nsteps)
        {
            throw std::out_of_range(
                std::format("Exodus step {} out of range (file '{}' has {} steps).", requested, filepath, nsteps));
        }
        TimeStep step = reader->read_step(static_cast<size_t>(requested));
        mesh.point_data = std::move(step.point_data);
        mesh.field_data = std::move(step.field_data);
        for (size_t b = 0; b < mesh.cell_blocks.size() && b < step.cell_data.size(); ++b)
        {
            mesh.cell_blocks[b].cell_data = std::move(step.cell_data[b]);
        }
    }
    reader->close();
    return mesh;
}

void write_exodus(const DynamicMesh& mesh, const std::string& filepath, const IOArgs& args)
{
    auto writer = open_exodus_writer(filepath, args);
    writer->write_mesh(mesh);

    bool has_data = !mesh.point_data.empty() || !mesh.field_data.empty();
    for (const auto& blk : mesh.cell_blocks)
    {
        if (!blk.cell_data.empty())
        {
            has_data = true;
        }
    }

    if (has_data)
    {
        TimeStep step;
        step.time = double_arg(args, "time", 0.0);
        step.point_data = mesh.point_data;
        step.field_data = mesh.field_data;
        step.cell_data.reserve(mesh.cell_blocks.size());
        for (const auto& blk : mesh.cell_blocks)
        {
            step.cell_data.push_back(blk.cell_data);
        }
        writer->write_step(step);
    }
    writer->close();
}

void register_format()
{
    for (const char* ext : {"e", "exo", "ex2", "g", "gen", "exodus"})
    {
        FormatRegistry::readers()[ext] = read_exodus;
        FormatRegistry::writers()[ext] = write_exodus;
        TimeSeriesRegistry::readers()[ext] = open_exodus_reader;
        TimeSeriesRegistry::writers()[ext] = open_exodus_writer;
    }
}

} // namespace mesh_tools::io::exodus
