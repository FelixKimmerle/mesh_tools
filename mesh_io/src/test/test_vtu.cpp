#include "tests.hpp"

#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <print>
#include <stdexcept>
#include <string>
#include <vector>

#include <mesh.hpp>
#include <mesh_io.hpp>
#include <formats/io_vtu.hpp>

namespace mesh_tools::test
{
namespace
{

int g_failures = 0;

void check(bool ok, const std::string& what)
{
    std::println("[{}] {}", ok ? "PASS" : "FAIL", what);
    if (!ok)
        g_failures++;
}

template <typename T>
const std::vector<T>& get_data(const std::unordered_map<std::string, Field>& fields, const std::string& name)
{
    return std::get<std::vector<T>>(fields.at(name).data);
}

DynamicMesh data_mesh()
{
    using namespace elements;
    DynamicMesh mesh = generate_primitive_mesh(Hex).to_dynamic();
    const size_t n = 8; // hex has 8 points

    auto add_point_field = [&](const std::string& name, size_t comps, DataVariant data) {
        Field f;
        f.name = name;
        f.num_components = comps;
        f.data = std::move(data);
        mesh.point_data[name] = std::move(f);
    };

    std::vector<int8_t> i8(n);
    std::vector<uint8_t> u8(n);
    std::vector<int32_t> i32(n);
    std::vector<int64_t> i64(n);
    std::vector<float> f32(n);
    std::vector<double> f64(n);
    for (size_t p = 0; p < n; ++p)
    {
        i8[p] = static_cast<int8_t>(static_cast<int>(p * 3) % 100 - 50);
        u8[p] = static_cast<uint8_t>(p * 7 % 250);
        i32[p] = static_cast<int32_t>(p * 1000 - 5000);
        i64[p] = static_cast<int64_t>(p * 100000 + 7);
        f32[p] = static_cast<float>(p) * 1.5f;
        f64[p] = static_cast<double>(p) * 0.25 + 1.0 / 3.0;
    }
    add_point_field("i8", 1, DataVariant{std::move(i8)});
    add_point_field("u8", 1, DataVariant{std::move(u8)});
    add_point_field("i32", 1, DataVariant{std::move(i32)});
    add_point_field("i64", 1, DataVariant{std::move(i64)});
    add_point_field("f32", 1, DataVariant{std::move(f32)});
    add_point_field("f64", 1, DataVariant{std::move(f64)});

    auto add_cell_field = [&](const std::string& name, size_t comps, DataVariant data) {
        Field f;
        f.name = name;
        f.num_components = comps;
        f.data = std::move(data);
        mesh.cell_blocks[0].cell_data[name] = std::move(f);
    };
    add_cell_field("c_i32", 2, DataVariant{std::vector<int32_t>{123, -456}});
    add_cell_field("c_f64", 2, DataVariant{std::vector<double>{0.5, -2.5}});
    add_cell_field("c_i64", 2, DataVariant{std::vector<int64_t>{9000000000LL, -9000000001LL}});

    return mesh;
}

void write_text_file(const std::string& path, const std::string& content)
{
    std::ofstream out(path);
    out << content;
}

bool vectors_equal(const std::vector<double>& a, const std::vector<double>& b)
{
    if (a.size() != b.size())
        return false;
    for (size_t i = 0; i < a.size(); ++i)
        if (std::abs(a[i] - b[i]) > 1e-12)
            return false;
    return true;
}

// ---------------------------------------------------------------------------
// T1: point/cell data of different scalar types survives a round-trip
// ---------------------------------------------------------------------------
void test_datatype_roundtrip(const std::string& format, bool compress)
{
    const std::string path = "res/test_data_" + format + (compress ? "_z.vtu" : ".vtu");
    DynamicMesh mesh = data_mesh();
    io::write(mesh, path, {{"format", format}, {"compress", compress}});
    DynamicMesh back = io::read(path);

    const std::string ctx = format + (compress ? " compress" : "");

    // Int8/UInt8/Int16 are canonicalized to Int32 by the reader.
    std::vector<int32_t> i8_exp, u8_exp;
    for (size_t p = 0; p < 8; ++p)
    {
        i8_exp.push_back(static_cast<int>(p * 3) % 100 - 50);
        u8_exp.push_back(static_cast<int>(p * 7 % 250));
    }
    check(get_data<int32_t>(back.point_data, "i8") == i8_exp, "point_data i8 " + ctx);
    check(get_data<int32_t>(back.point_data, "u8") == u8_exp, "point_data u8 " + ctx);

    std::vector<int32_t> i32_exp, i64_exp_i32; // i64 comes back as Int64
    std::vector<int64_t> i64_exp;
    std::vector<float> f32_exp;
    std::vector<double> f64_exp;
    for (size_t p = 0; p < 8; ++p)
    {
        i32_exp.push_back(static_cast<int32_t>(p * 1000 - 5000));
        i64_exp.push_back(static_cast<int64_t>(p * 100000 + 7));
        f32_exp.push_back(static_cast<float>(p) * 1.5f);
        f64_exp.push_back(static_cast<double>(p) * 0.25 + 1.0 / 3.0);
    }
    check(get_data<int32_t>(back.point_data, "i32") == i32_exp, "point_data i32 " + ctx);
    check(get_data<int64_t>(back.point_data, "i64") == i64_exp, "point_data i64 " + ctx);

    const auto& f32_got = get_data<float>(back.point_data, "f32");
    bool f32_ok = f32_got.size() == f32_exp.size();
    for (size_t i = 0; f32_ok && i < f32_exp.size(); ++i)
        f32_ok = f32_got[i] == f32_exp[i];
    check(f32_ok, "point_data f32 " + ctx);
    check(vectors_equal(get_data<double>(back.point_data, "f64"), f64_exp), "point_data f64 " + ctx);

    const auto& cd = back.cell_blocks[0].cell_data;
    check(get_data<int32_t>(cd, "c_i32") == std::vector<int32_t>{123, -456}, "cell_data i32 " + ctx);
    check(vectors_equal(get_data<double>(cd, "c_f64"), {0.5, -2.5}), "cell_data f64 " + ctx);
    check(get_data<int64_t>(cd, "c_i64") == std::vector<int64_t>{9000000000LL, -9000000001LL},
          "cell_data i64 " + ctx);
}

// ---------------------------------------------------------------------------
// T2: multi-component (vector/tensor) data round-trips with its shape
// ---------------------------------------------------------------------------
void test_multicomponent_data()
{
    using namespace elements;
    DynamicMesh mesh = generate_primitive_mesh(Hex).to_dynamic();

    // 3d vector field: value = (p + 0.5, 2*p, -p/2)
    Field vel;
    vel.name = "velocity";
    vel.num_components = 3;
    std::vector<double> vel_data;
    for (size_t p = 0; p < 8; ++p)
        for (size_t c = 0; c < 3; ++c)
            vel_data.push_back(static_cast<double>(p) + c * 1.5 - 1.0);
    vel.data = DataVariant{std::move(vel_data)};
    mesh.point_data["velocity"] = std::move(vel);

    // 2-component int cell data: cell p gets (p, -p)
    Field tag;
    tag.name = "tag2";
    tag.num_components = 2;
    std::vector<int32_t> tag_data;
    for (size_t cell = 0; cell < 1; ++cell)
    {
        tag_data.push_back(static_cast<int32_t>(cell * 3 + 1));
        tag_data.push_back(-static_cast<int32_t>(cell * 3 + 1));
    }
    tag.data = DataVariant{std::move(tag_data)};
    mesh.cell_blocks[0].cell_data["tag2"] = std::move(tag);

    const std::string path = "res/test_data_vector.vtu";
    io::write(mesh, path, {{"format", "binary"}, {"compress", true}});
    DynamicMesh back = io::read(path);

    const Field& vel_back = back.point_data.at("velocity");
    check(vel_back.num_components == 3, "vector field: num_components preserved");
    bool vel_ok = true;
    const auto& vd = std::get<std::vector<double>>(vel_back.data);
    for (size_t p = 0; p < 8 && vel_ok; ++p)
        for (size_t c = 0; c < 3; ++c)
            if (std::abs(vd[p * 3 + c] - (static_cast<double>(p) + c * 1.5 - 1.0)) > 1e-12)
                vel_ok = false;
    check(vel_ok, "vector field: values intact (component interleaving)");

    const Field& tag_back = back.cell_blocks[0].cell_data.at("tag2");
    check(tag_back.num_components == 2, "cell vector field: num_components preserved");
    check(std::get<std::vector<int32_t>>(tag_back.data) == std::vector<int32_t>{1, -1},
          "cell vector field: values intact");

    // Ragged data must be rejected.
    Field bad;
    bad.name = "bad";
    bad.num_components = 3;
    bad.data = DataVariant{std::vector<double>(8, 1.0)}; // 8 not divisible by 3
    DynamicMesh bad_mesh;
    bad_mesh.points = CoordsVariant{std::vector<double>(3, 0.0)};
    bad_mesh.point_data["bad"] = std::move(bad);
    bool threw = false;
    try
    {
        io::write(bad_mesh, "res/test_data_bad.vtu", {{"format", "ascii"}});
    }
    catch (const std::runtime_error&)
    {
        threw = true;
    }
    check(threw, "ragged data (size % num_components != 0) is rejected");
}

// ---------------------------------------------------------------------------
// T3: complex fields are written as _real/_imag and can be merged back
// ---------------------------------------------------------------------------
void test_complex_data()
{
    using namespace elements;
    DynamicMesh mesh = generate_primitive_mesh(Hex).to_dynamic();

    // 2-component complex point field
    Field wave;
    wave.name = "wave";
    wave.num_components = 2;
    std::vector<std::complex<double>> wave_data;
    for (size_t p = 0; p < 8; ++p)
        for (size_t c = 0; c < 2; ++c)
            wave_data.emplace_back(static_cast<double>(p) + c + 0.5, -static_cast<double>(p +c) * 0.25);
    wave.data = DataVariant{std::move(wave_data)};
    mesh.point_data["wave"] = std::move(wave);

    // complex cell field
    Field cplx;
    cplx.name = "cplx";
    cplx.num_components = 1;
    cplx.data = DataVariant{std::vector<std::complex<double>>{{42.0, -1.0}}};
    mesh.cell_blocks[0].cell_data["cplx"] = std::move(cplx);

    const std::string path = "res/test_data_complex.vtu";
    io::write(mesh, path, {{"format", "binary"}, {"compress", true}});

    // Without the flag: split arrays
    DynamicMesh back = io::read(path);
    check(back.point_data.count("wave") == 0 && back.point_data.count("wave_real") == 1 &&
              back.point_data.count("wave_imag") == 1,
          "complex: written as wave_real + wave_imag");
    check(back.point_data.at("wave_real").num_components == 2, "complex: num_components kept in split arrays");
    check(std::get<std::vector<double>>(back.point_data.at("wave_real").data).size() == 16,
          "complex: 8 points x 2 components = 16 real values");

    // Explicit merge
    back.merge_complex();
    check(back.point_data.count("wave") == 1 && back.point_data.count("wave_real") == 0, "complex: merge_complex()");
    const auto& wv = std::get<std::vector<std::complex<double>>>(back.point_data.at("wave").data);
    bool wave_ok = wv.size() == 16;
    for (size_t p = 0; wave_ok && p < 8; ++p)
        for (size_t c = 0; c < 2; ++c)
        {
            std::complex<double> expect(static_cast<double>(p) + c + 0.5,
                                        -static_cast<double>(p + c) * 0.25);
            size_t i = p * 2 + c;
            wave_ok = (wv[i] == expect);
        }
    check(wave_ok, "complex: merged point values intact");

    const auto& cv = std::get<std::vector<std::complex<double>>>(
        back.cell_blocks[0].cell_data.at("cplx").data);
    check(cv == std::vector<std::complex<double>>{{42.0, -1.0}},
          "complex: merged cell values intact");

    // Reader flag
    DynamicMesh merged_read = io::read(path, {{"merge_complex", true}});
    check(merged_read.point_data.count("wave") == 1 && merged_read.point_data.count("wave_real") == 0,
          "complex: merge_complex=True reader flag");
    const auto& wv2 = std::get<std::vector<std::complex<double>>>(merged_read.point_data.at("wave").data);
    check(wv2 == wv, "complex: flag merge matches explicit merge");
}

// ---------------------------------------------------------------------------
// T4: multiple <Piece> entries are merged into one mesh
// ---------------------------------------------------------------------------
std::string piece_xml(const std::string& pts, const std::string& pid, const std::string& cid,
                      bool with_point_data = true)
{
    std::string pd = with_point_data ? R"(
      <PointData>
        <DataArray type="Int32" Name="pid" NumberOfComponents="1" format="ascii"> )" + pid +
                                     R"( </DataArray>
      </PointData>)" : "";
    return R"(
    <Piece NumberOfPoints="4" NumberOfCells="1">
      <Points>
        <DataArray type="Float64" NumberOfComponents="3" format="ascii"> )" + pts +
           R"( </DataArray>
      </Points>
      <Cells>
        <DataArray type="Int32" Name="connectivity" format="ascii"> 0 1 2 3 </DataArray>
        <DataArray type="Int32" Name="offsets" format="ascii"> 4 </DataArray>
        <DataArray type="UInt8" Name="types" format="ascii"> 10 </DataArray>
      </Cells>)" + pd + R"(
      <CellData>
        <DataArray type="Int32" Name="cid" NumberOfComponents="1" format="ascii"> )" + cid +
           R"( </DataArray>
      </CellData>
    </Piece>)";
}

void test_multipiece()
{
    const std::string xml = R"(<?xml version="1.0"?>
<VTKFile type="UnstructuredGrid" version="0.1" byte_order="LittleEndian" header_type="UInt32">
  <UnstructuredGrid>)" + piece_xml("0 0 0 1 0 0 0 1 0 0 0 1", "10 11 12 13", "100") +
                            piece_xml("5 0 0 6 0 0 5 1 0 5 0 1", "20 21 22 23", "200") +
                            R"(
  </UnstructuredGrid>
</VTKFile>
)";
    const std::string path = "res/test_data_multipiece.vtu";
    write_text_file(path, xml);
    DynamicMesh mesh = io::read(path);

    check(mesh.cell_blocks.size() == 1, "multipiece: single merged tet block");
    check(std::get<std::vector<double>>(mesh.points).size() == 24, "multipiece: 8 points (2x4)");
    const auto& conn = std::get<std::vector<int64_t>>(mesh.cell_blocks[0].connectivity);
    check(conn == std::vector<int64_t>{0, 1, 2, 3, 4, 5, 6, 7},
          "multipiece: piece 2 connectivity offset by 4");

    const auto& pid = get_data<int32_t>(mesh.point_data, "pid");
    check(pid == std::vector<int32_t>{10, 11, 12, 13, 20, 21, 22, 23},
          "multipiece: point data concatenated in piece order");

    const auto& cid = get_data<int32_t>(mesh.cell_blocks[0].cell_data, "cid");
    check(cid == std::vector<int32_t>{100, 200}, "multipiece: cell data sliced per merged cell");

    // A field that only exists in some pieces must be rejected.
    const std::string bad_xml = R"(<?xml version="1.0"?>
<VTKFile type="UnstructuredGrid" version="0.1" byte_order="LittleEndian" header_type="UInt32">
  <UnstructuredGrid>)" + piece_xml("0 0 0 1 0 0 0 1 0 0 0 1", "10 11 12 13", "100") +
                              piece_xml("5 0 0 6 0 0 5 1 0 5 0 1", "20 21 22 23", "200", false) +
                              R"(
  </UnstructuredGrid>
</VTKFile>
)";
    write_text_file(path, bad_xml);
    bool threw = false;
    try
    {
        io::read(path);
    }
    catch (const std::runtime_error&)
    {
        threw = true;
    }
    check(threw, "multipiece: field missing in one piece is rejected");
}

// ---------------------------------------------------------------------------
// T5: compound cell types are decomposed into primitives
// ---------------------------------------------------------------------------
void test_decomposition()
{
    // 34 points, one per node of the cells below.
    std::string pts;
    for (int k = 0; k < 34; ++k)
        pts += std::to_string(k) + " " + std::to_string(k * 0.1) + " 0 ";

    // Cell layout: node ranges are
    //   POLY_VERTEX       0-2    -> 3 point cells
    //   POLY_LINE         3-6    -> 3 line cells
    //   TRIANGLE_STRIP    7-11   -> 3 triangle cells
    //   PENTAGONAL_PRISM  12-21  -> 3 wedge cells
    //   HEXAGONAL_PRISM   22-33  -> 4 wedge cells
    const std::string xml = R"(<?xml version="1.0"?>
<VTKFile type="UnstructuredGrid" version="0.1" byte_order="LittleEndian" header_type="UInt32">
  <UnstructuredGrid>
    <Piece NumberOfPoints="34" NumberOfCells="5">
      <Points>
        <DataArray type="Float64" NumberOfComponents="3" format="ascii"> )" + pts + R"( </DataArray>
      </Points>
      <Cells>
        <DataArray type="Int32" Name="connectivity" format="ascii"> 0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20 21 22 23 24 25 26 27 28 29 30 31 32 33 </DataArray>
        <DataArray type="Int32" Name="offsets" format="ascii"> 3 7 12 22 34 </DataArray>
        <DataArray type="UInt8" Name="types" format="ascii"> 2 4 6 15 16 </DataArray>
      </Cells>
      <CellData>
        <DataArray type="Int32" Name="mid" NumberOfComponents="1" format="ascii"> 1 2 3 4 5 </DataArray>
      </CellData>
    </Piece>
  </UnstructuredGrid>
</VTKFile>
)";
    const std::string path = "res/test_data_decompose.vtu";
    write_text_file(path, xml);
    DynamicMesh mesh = io::read(path);

    check(mesh.cell_blocks.size() == 4, "decomposition: point/line/triangle/wedge blocks created");

    auto block_conn = [&](const std::string& name) -> const std::vector<int64_t>& {
        for (const auto& b : mesh.cell_blocks)
            if (b.name == name)
                return std::get<std::vector<int64_t>>(b.connectivity);
        throw std::runtime_error("no block " + name);
    };
    auto block_data = [&](const std::string& block, const std::string& field) -> const std::vector<int32_t>& {
        for (const auto& b : mesh.cell_blocks)
            if (b.name == block)
                return get_data<int32_t>(b.cell_data, field);
        throw std::runtime_error("no block " + block);
    };

    check(block_conn("Point_block") == std::vector<int64_t>{0, 1, 2}, "poly_vertex: 3 point cells");
    check(block_conn("Line_block") == std::vector<int64_t>{3, 4, 4, 5, 5, 6}, "poly_line: 3 line cells");
    check(block_conn("Triangle_block") == std::vector<int64_t>{7, 8, 9, 9, 8, 10, 9, 10, 11},
          "triangle_strip: 3 triangle cells with alternating winding");
    check(block_conn("Wedge_block") ==
              std::vector<int64_t>{12, 13, 14, 17, 18, 19, 12, 14, 15, 17, 19, 20,
                                   12, 15, 16, 17, 20, 21, 22, 23, 24, 28, 29, 30,
                                   22, 24, 25, 28, 30, 31, 22, 25, 26, 28, 31, 32,
                                   22, 26, 27, 28, 32, 33},
          "pentagonal/hexagonal prism: 3 + 4 fan wedges");

    check(block_data("Point_block", "mid") == std::vector<int32_t>{1, 1, 1},
          "decomposition: children inherit parent cell data (points)");
    check(block_data("Line_block", "mid") == std::vector<int32_t>{2, 2, 2},
          "decomposition: children inherit parent cell data (lines)");
    check(block_data("Triangle_block", "mid") == std::vector<int32_t>{3, 3, 3},
          "decomposition: children inherit parent cell data (triangles)");
    check(block_data("Wedge_block", "mid") == std::vector<int32_t>{4, 4, 4, 5, 5, 5, 5},
          "decomposition: children inherit parent cell data (wedges)");
}

// ---------------------------------------------------------------------------
// T6: VTK_POLYGON is rejected with a clear error
// ---------------------------------------------------------------------------
void test_polygon_rejected()
{
    const std::string xml = R"(<?xml version="1.0"?>
<VTKFile type="UnstructuredGrid" version="0.1" byte_order="LittleEndian" header_type="UInt32">
  <UnstructuredGrid>
    <Piece NumberOfPoints="5" NumberOfCells="1">
      <Points>
        <DataArray type="Float64" NumberOfComponents="3" format="ascii"> 0 0 0 1 0 0 1 1 0 0 1 0 0.5 0.5 0 </DataArray>
      </Points>
      <Cells>
        <DataArray type="Int32" Name="connectivity" format="ascii"> 0 1 2 3 4 </DataArray>
        <DataArray type="Int32" Name="offsets" format="ascii"> 5 </DataArray>
        <DataArray type="UInt8" Name="types" format="ascii"> 7 </DataArray>
      </Cells>
    </Piece>
  </UnstructuredGrid>
</VTKFile>
)";
    write_text_file("res/test_data_polygon.vtu", xml);
    bool threw = false;
    try
    {
        io::read("res/test_data_polygon.vtu");
    }
    catch (const std::runtime_error&)
    {
        threw = true;
    }
    check(threw, "VTK_POLYGON is rejected (not implemented yet)");
}

} // namespace

int run_vtu_tests()
{
    io::vtu::register_format();

    for (const std::string& format : {"ascii", "binary", "appended"})
    {
        test_datatype_roundtrip(format, false);
        test_datatype_roundtrip(format, true);
    }
    test_multicomponent_data();
    test_complex_data();
    test_multipiece();
    test_decomposition();
    test_polygon_rejected();

    if (g_failures > 0)
        std::println("{} data I/O checks failed", g_failures);
    else
        std::println("All data I/O checks passed");
    return g_failures;
}

} // namespace mesh_tools::test
