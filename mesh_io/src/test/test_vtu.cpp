#include "tests.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <format>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <print>
#include <stdexcept>
#include <string>
#include <vector>

#include <base64.h>
#include <formats/io_vtu.hpp>
#include <mesh.hpp>
#include <mesh_io.hpp>
#include <pugixml.hpp>

namespace mesh_tools::test
{
namespace
{

int g_failures = 0;

void check(bool ok, const std::string& what)
{
    std::println("[{}] {}", ok ? "PASS" : "FAIL", what);
    if (!ok)
    {
        g_failures++;
    }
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
    std::vector<int16_t> i16(n);
    std::vector<uint16_t> u16(n);
    std::vector<uint32_t> u32(n);
    std::vector<uint64_t> u64(n);
    std::vector<int32_t> i32(n);
    std::vector<int64_t> i64(n);
    std::vector<float> f32(n);
    std::vector<double> f64(n);
    for (size_t p = 0; p < n; ++p)
    {
        i8[p] = static_cast<int8_t>(static_cast<int>(p * 3) % 100 - 50);
        u8[p] = static_cast<uint8_t>(p * 7 % 250);
        i16[p] = static_cast<int16_t>(static_cast<int>(p) * 1000 - 4000);
        u16[p] = static_cast<uint16_t>(p * 9000);
        u32[p] = static_cast<uint32_t>(4000000000u - p);
        u64[p] = static_cast<uint64_t>(18000000000000000000ull + p);
        i32[p] = static_cast<int32_t>(p * 1000 - 5000);
        i64[p] = static_cast<int64_t>(p * 100000 + 7);
        f32[p] = static_cast<float>(p) * 1.5f;
        f64[p] = static_cast<double>(p) * 0.25 + 1.0 / 3.0;
    }
    add_point_field("i8", 1, DataVariant{std::move(i8)});
    add_point_field("u8", 1, DataVariant{std::move(u8)});
    add_point_field("i16", 1, DataVariant{std::move(i16)});
    add_point_field("u16", 1, DataVariant{std::move(u16)});
    add_point_field("u32", 1, DataVariant{std::move(u32)});
    add_point_field("u64", 1, DataVariant{std::move(u64)});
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
    {
        return false;
    }
    for (size_t i = 0; i < a.size(); ++i)
    {
        if (std::abs(a[i] - b[i]) > 1e-12)
        {
            return false;
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// T1: point/cell data of different scalar types survives a round-trip
// ---------------------------------------------------------------------------
void test_datatype_roundtrip(const std::string& format, bool compress, const std::string& header_type = "UInt32")
{
    const std::string path = test_output_path("test_data_" + format + (compress ? "_z" : "") +
                                              (header_type == "UInt64" ? "_h64" : "") + ".vtu");
    DynamicMesh mesh = data_mesh();
    io::write(mesh, path, {{"format", format}, {"compress", compress}, {"header_type", header_type}});
    DynamicMesh back = io::read(path);

    const std::string ctx = format + (compress ? " compress" : "") + " " + header_type;

    // Every VTU type is read back with its exact C++ type.
    const DynamicMesh orig = data_mesh();
    for (const char* name : {"i8", "u8", "i16", "u16", "u32", "u64"})
    {
        check(back.point_data.at(name).data == orig.point_data.at(name).data,
              std::string("point_data ") + name + " " + ctx);
    }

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
    {
        f32_ok = f32_got[i] == f32_exp[i];
    }
    check(f32_ok, "point_data f32 " + ctx);
    check(vectors_equal(get_data<double>(back.point_data, "f64"), f64_exp), "point_data f64 " + ctx);

    const auto& cd = back.cell_blocks[0].cell_data;
    check(get_data<int32_t>(cd, "c_i32") == std::vector<int32_t>{123, -456}, "cell_data i32 " + ctx);
    check(vectors_equal(get_data<double>(cd, "c_f64"), {0.5, -2.5}), "cell_data f64 " + ctx);
    check(get_data<int64_t>(cd, "c_i64") == std::vector<int64_t>{9000000000LL, -9000000001LL}, "cell_data i64 " + ctx);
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
    {
        for (size_t c = 0; c < 3; ++c)
        {
            vel_data.push_back(static_cast<double>(p) + c * 1.5 - 1.0);
        }
    }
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

    const std::string path = test_output_path("test_data_vector.vtu");
    io::write(mesh, path, {{"format", "binary"}, {"compress", true}});
    DynamicMesh back = io::read(path);

    const Field& vel_back = back.point_data.at("velocity");
    check(vel_back.num_components == 3, "vector field: num_components preserved");
    bool vel_ok = true;
    const auto& vd = std::get<std::vector<double>>(vel_back.data);
    for (size_t p = 0; p < 8 && vel_ok; ++p)
    {
        for (size_t c = 0; c < 3; ++c)
        {
            if (std::abs(vd[p * 3 + c] - (static_cast<double>(p) + c * 1.5 - 1.0)) > 1e-12)
            {
                vel_ok = false;
            }
        }
    }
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
        io::write(bad_mesh, test_output_path("test_data_bad.vtu"), {{"format", "ascii"}});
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
    {
        for (size_t c = 0; c < 2; ++c)
        {
            wave_data.emplace_back(static_cast<double>(p) + c + 0.5, -static_cast<double>(p + c) * 0.25);
        }
    }
    wave.data = DataVariant{std::move(wave_data)};
    mesh.point_data["wave"] = std::move(wave);

    // complex cell field
    Field cplx;
    cplx.name = "cplx";
    cplx.num_components = 1;
    cplx.data = DataVariant{std::vector<std::complex<double>>{{42.0, -1.0}}};
    mesh.cell_blocks[0].cell_data["cplx"] = std::move(cplx);

    // complex field_data
    Field fdata;
    fdata.name = "impedance";
    fdata.num_components = 1;
    fdata.data = DataVariant{std::vector<std::complex<double>>{{1.5, -2.25}, {3.0, 4.0}}};
    mesh.field_data["impedance"] = std::move(fdata);

    const std::string path = test_output_path("test_data_complex.vtu");
    io::write(mesh, path, {{"format", "binary"}, {"compress", true}});

    // Without the flag: split arrays
    DynamicMesh back = io::read(path);
    check(back.point_data.count("wave") == 0 && back.point_data.count("wave_real") == 1 &&
              back.point_data.count("wave_imag") == 1,
          "complex: written as wave_real + wave_imag");
    check(back.field_data.count("impedance") == 0 && back.field_data.count("impedance_real") == 1 &&
              back.field_data.count("impedance_imag") == 1,
          "complex: field_data written as impedance_real + impedance_imag");
    check(back.point_data.at("wave_real").num_components == 2, "complex: num_components kept in split arrays");
    check(std::get<std::vector<double>>(back.point_data.at("wave_real").data).size() == 16,
          "complex: 8 points x 2 components = 16 real values");

    // Explicit merge
    back.merge_complex();
    check(back.point_data.count("wave") == 1 && back.point_data.count("wave_real") == 0, "complex: merge_complex()");
    check(back.field_data.count("impedance") == 1 && back.field_data.count("impedance_real") == 0,
          "complex: merge_complex() merges field_data");
    const auto& wv = std::get<std::vector<std::complex<double>>>(back.point_data.at("wave").data);
    bool wave_ok = wv.size() == 16;
    for (size_t p = 0; wave_ok && p < 8; ++p)
    {
        for (size_t c = 0; c < 2; ++c)
        {
            std::complex<double> expect(static_cast<double>(p) + c + 0.5, -static_cast<double>(p + c) * 0.25);
            size_t i = p * 2 + c;
            wave_ok = (wv[i] == expect);
        }
    }
    check(wave_ok, "complex: merged point values intact");

    const auto& cv = std::get<std::vector<std::complex<double>>>(back.cell_blocks[0].cell_data.at("cplx").data);
    check(cv == std::vector<std::complex<double>>{{42.0, -1.0}}, "complex: merged cell values intact");

    const auto& fv = std::get<std::vector<std::complex<double>>>(back.field_data.at("impedance").data);
    check(fv == std::vector<std::complex<double>>{{1.5, -2.25}, {3.0, 4.0}}, "complex: merged field_data intact");

    // Reader flag
    DynamicMesh merged_read = io::read(path, {{"merge_complex", true}});
    check(merged_read.point_data.count("wave") == 1 && merged_read.point_data.count("wave_real") == 0,
          "complex: merge_complex=True reader flag");
    check(merged_read.field_data.count("impedance") == 1 && merged_read.field_data.count("impedance_real") == 0,
          "complex: merge_complex=True reader flag merges field_data");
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
        <DataArray type="Int32" Name="pid" NumberOfComponents="1" format="ascii"> )" +
                                           pid +
                                           R"( </DataArray>
      </PointData>)"
                                     : "";
    return R"(
    <Piece NumberOfPoints="4" NumberOfCells="1">
      <Points>
        <DataArray type="Float64" NumberOfComponents="3" format="ascii"> )" +
           pts +
           R"( </DataArray>
      </Points>
      <Cells>
        <DataArray type="Int32" Name="connectivity" format="ascii"> 0 1 2 3 </DataArray>
        <DataArray type="Int32" Name="offsets" format="ascii"> 4 </DataArray>
        <DataArray type="UInt8" Name="types" format="ascii"> 10 </DataArray>
      </Cells>)" +
           pd + R"(
      <CellData>
        <DataArray type="Int32" Name="cid" NumberOfComponents="1" format="ascii"> )" +
           cid +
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
    const std::string path = test_output_path("test_data_multipiece.vtu");
    write_text_file(path, xml);
    DynamicMesh mesh = io::read(path);

    check(mesh.cell_blocks.size() == 1, "multipiece: single merged tet block");
    check(std::get<std::vector<double>>(mesh.points).size() == 24, "multipiece: 8 points (2x4)");
    const auto& conn = std::get<std::vector<int64_t>>(mesh.cell_blocks[0].connectivity);
    check(conn == std::vector<int64_t>{0, 1, 2, 3, 4, 5, 6, 7}, "multipiece: piece 2 connectivity offset by 4");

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
    {
        pts += std::to_string(k) + " " + std::to_string(k * 0.1) + " 0 ";
    }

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
        <DataArray type="Float64" NumberOfComponents="3" format="ascii"> )" +
                            pts + R"( </DataArray>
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
    const std::string path = test_output_path("test_data_decompose.vtu");
    write_text_file(path, xml);
    DynamicMesh mesh = io::read(path);

    check(mesh.cell_blocks.size() == 4, "decomposition: point/line/triangle/wedge blocks created");

    auto block_conn = [&](const std::string& name) -> const std::vector<int64_t>& {
        for (const auto& b : mesh.cell_blocks)
        {
            if (b.name == name)
            {
                return std::get<std::vector<int64_t>>(b.connectivity);
            }
        }
        throw std::runtime_error("no block " + name);
    };
    auto block_data = [&](const std::string& block, const std::string& field) -> const std::vector<int32_t>& {
        for (const auto& b : mesh.cell_blocks)
        {
            if (b.name == block)
            {
                return get_data<int32_t>(b.cell_data, field);
            }
        }
        throw std::runtime_error("no block " + block);
    };

    check(block_conn("Point_block") == std::vector<int64_t>{0, 1, 2}, "poly_vertex: 3 point cells");
    check(block_conn("Line_block") == std::vector<int64_t>{3, 4, 4, 5, 5, 6}, "poly_line: 3 line cells");
    check(block_conn("Triangle_block") == std::vector<int64_t>{7, 8, 9, 9, 8, 10, 9, 10, 11},
          "triangle_strip: 3 triangle cells with alternating winding");
    check(block_conn("Wedge_block") == std::vector<int64_t>{12, 13, 14, 17, 18, 19, 12, 14, 15, 17, 19, 20, 12, 15,
                                                            16, 17, 20, 21, 22, 23, 24, 28, 29, 30, 22, 24, 25, 28,
                                                            30, 31, 22, 25, 26, 28, 31, 32, 22, 26, 27, 28, 32, 33},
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
// T6: VTK_POLYGON is triangulated (ear clipping, concave allowed); the
//     triangles inherit the polygon's cell data, mixed with native triangles
// ---------------------------------------------------------------------------
void test_polygon_triangulated()
{
    // cell 0: triangle, cell 1: concave L-shaped hexagon (area 3), cell 2: triangle
    const std::string xml = R"(<?xml version="1.0"?>
<VTKFile type="UnstructuredGrid" version="0.1" byte_order="LittleEndian" header_type="UInt32">
  <UnstructuredGrid>
    <Piece NumberOfPoints="9" NumberOfCells="3">
      <Points>
        <DataArray type="Float64" NumberOfComponents="3" format="ascii">
          0 0 0  2 0 0  2 1 0  1 1 0  1 2 0  0 2 0  5 0 0  6 0 0  5 1 0 </DataArray>
      </Points>
      <Cells>
        <DataArray type="Int32" Name="connectivity" format="ascii"> 6 7 8  0 1 2 3 4 5  8 7 6 </DataArray>
        <DataArray type="Int32" Name="offsets" format="ascii"> 3 9 12 </DataArray>
        <DataArray type="UInt8" Name="types" format="ascii"> 5 7 5 </DataArray>
      </Cells>
      <CellData>
        <DataArray type="Int32" Name="mid" NumberOfComponents="1" format="ascii"> 5 7 9 </DataArray>
        <DataArray type="Float64" Name="vec" NumberOfComponents="2" format="ascii"> 0.5 -0.5 0.7 -0.7 0.9 -0.9 </DataArray>
      </CellData>
    </Piece>
  </UnstructuredGrid>
</VTKFile>
)";
    write_text_file(test_output_path("test_data_polygon.vtu"), xml);
    DynamicMesh mesh = io::read(test_output_path("test_data_polygon.vtu"));
    check(mesh.cell_blocks.size() == 1, "polygon: triangles merged into one Triangle block");
    if (mesh.cell_blocks.size() != 1)
    {
        return;
    }
    const auto& block = mesh.cell_blocks[0];
    const auto& conn = std::get<std::vector<int64_t>>(block.connectivity);
    check(conn.size() == 3 * 6, "polygon: hexagon -> 4 triangles, plus 2 native triangles");
    check(get_data<int32_t>(block.cell_data, "mid") == std::vector<int32_t>{5, 7, 7, 7, 7, 9},
          "polygon: cell data follows the file order (inherited by the children)");
    check(get_data<double>(block.cell_data, "vec") ==
              std::vector<double>{0.5, -0.5, 0.7, -0.7, 0.7, -0.7, 0.7, -0.7, 0.7, -0.7, 0.9, -0.9},
          "polygon: multi-component cell data is copied per child");

    // The 4 triangles must tile the L exactly: positive orientation, total area 3,
    // no triangle covering the notch (centroid in [1,2]x[1,2]).
    const auto& pts = std::get<std::vector<double>>(mesh.points);
    double area = 0.0;
    bool oriented = true, outside_notch = true;
    for (size_t t = 1; t <= 4; ++t)
    {
        const int64_t* c = &conn[3 * t];
        auto x = [&](int k) { return pts[3 * c[k]]; };
        auto y = [&](int k) { return pts[3 * c[k] + 1]; };
        const double a = 0.5 * ((x(1) - x(0)) * (y(2) - y(0)) - (y(1) - y(0)) * (x(2) - x(0)));
        oriented = oriented && a > 0.0;
        area += a;
        const double cx = (x(0) + x(1) + x(2)) / 3.0, cy = (y(0) + y(1) + y(2)) / 3.0;
        outside_notch = outside_notch && !(cx > 1.0 && cy > 1.0);
    }
    check(oriented, "polygon: triangles keep the polygon's orientation");
    check(std::abs(area - 3.0) < 1e-12, "polygon: triangles cover the concave polygon (area 3)");
    check(outside_notch, "polygon: no triangle covers the concave notch");
}

// ---------------------------------------------------------------------------
// T7: ASCII nan / inf values (e.g. VTK's CellDataWithNan.vtu)
// ---------------------------------------------------------------------------
void test_ascii_nan_inf()
{
    const std::string xml = R"(<?xml version="1.0"?>
<VTKFile type="UnstructuredGrid" version="0.1" byte_order="LittleEndian">
  <UnstructuredGrid>
    <Piece NumberOfPoints="3" NumberOfCells="1">
      <PointData>
        <DataArray type="Float64" Name="v" format="ascii"> nan -inf +2.5 </DataArray>
      </PointData>
      <Points>
        <DataArray type="Float32" NumberOfComponents="3" format="ascii"> 0 0 0 1 0 0 0 1 0 </DataArray>
      </Points>
      <Cells>
        <DataArray type="Int64" Name="connectivity" format="ascii"> 0 1 2 </DataArray>
        <DataArray type="Int64" Name="offsets" format="ascii"> 3 </DataArray>
        <DataArray type="UInt8" Name="types" format="ascii"> 5 </DataArray>
      </Cells>
    </Piece>
  </UnstructuredGrid>
</VTKFile>
)";
    write_text_file(test_output_path("test_data_nan.vtu"), xml);
    DynamicMesh m = io::read(test_output_path("test_data_nan.vtu"));
    const auto& v = get_data<double>(m.point_data, "v");
    check(v.size() == 3 && std::isnan(v[0]) && std::isinf(v[1]) && v[1] < 0 && v[2] == 2.5, "ASCII nan / inf / +x");
}

// Little helpers to build binary payloads by hand.
template <typename T> void append_bytes(std::string& out, T value, bool big_endian = false)
{
    char bytes[sizeof(T)];
    std::memcpy(bytes, &value, sizeof(T));
    if (big_endian)
    {
        std::reverse(bytes, bytes + sizeof(T));
    }
    out.append(bytes, sizeof(T));
}

// ---------------------------------------------------------------------------
// T8: raw (non-base64) appended data with UInt64 headers, as written by VTK
// ---------------------------------------------------------------------------
void test_raw_appended_uint64()
{
    std::string raw;
    std::vector<size_t> offsets;
    auto add_array = [&](auto values) {
        offsets.push_back(raw.size());
        using T = typename decltype(values)::value_type;
        append_bytes<uint64_t>(raw, values.size() * sizeof(T));
        for (T v : values)
        {
            append_bytes(raw, v);
        }
    };
    add_array(std::vector<double>{0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1}); // points
    add_array(std::vector<int64_t>{0, 1, 2, 3});                        // connectivity
    add_array(std::vector<int64_t>{4});                                 // offsets
    add_array(std::vector<uint8_t>{10});                                // types (tet)
    add_array(std::vector<uint16_t>{7});                                // cell data

    std::string xml = std::format(R"(<?xml version="1.0"?>
<VTKFile type="UnstructuredGrid" version="1.0" byte_order="LittleEndian" header_type="UInt64">
  <UnstructuredGrid>
    <Piece NumberOfPoints="4" NumberOfCells="1">
      <CellData>
        <DataArray type="UInt16" Name="id" format="appended" offset="{}"/>
      </CellData>
      <Points>
        <DataArray type="Float64" NumberOfComponents="3" format="appended" offset="{}"/>
      </Points>
      <Cells>
        <DataArray type="Int64" Name="connectivity" format="appended" offset="{}"/>
        <DataArray type="Int64" Name="offsets" format="appended" offset="{}"/>
        <DataArray type="UInt8" Name="types" format="appended" offset="{}"/>
      </Cells>
    </Piece>
  </UnstructuredGrid>
  <AppendedData encoding="raw">
   _)",
                                  offsets[4], offsets[0], offsets[1], offsets[2], offsets[3]);
    xml += raw;
    xml += "\n  </AppendedData>\n</VTKFile>\n";
    std::ofstream(test_output_path("test_data_raw.vtu"), std::ios::binary) << xml;

    DynamicMesh m = io::read(test_output_path("test_data_raw.vtu"));
    check(std::get<std::vector<double>>(m.points).size() == 12, "raw appended points");
    check(m.cell_blocks.size() == 1 && m.cell_blocks[0].element_type == elements::Tet, "raw appended cells");
    check(get_data<uint16_t>(m.cell_blocks[0].cell_data, "id") == std::vector<uint16_t>{7}, "raw appended cell data");
}

// ---------------------------------------------------------------------------
// T9: BigEndian inline binary data
// ---------------------------------------------------------------------------
void test_big_endian()
{
    auto encode = [](auto values) {
        using T = typename decltype(values)::value_type;
        std::string bytes;
        append_bytes<uint32_t>(bytes, static_cast<uint32_t>(values.size() * sizeof(T)), true);
        for (T v : values)
        {
            append_bytes(bytes, v, true);
        }
        return base64_encode(reinterpret_cast<const unsigned char*>(bytes.data()), bytes.size());
    };
    const std::string xml = std::format(R"(<?xml version="1.0"?>
<VTKFile type="UnstructuredGrid" version="0.1" byte_order="BigEndian" header_type="UInt32">
  <UnstructuredGrid>
    <Piece NumberOfPoints="3" NumberOfCells="1">
      <PointData>
        <DataArray type="Int32" Name="p" format="binary">{}</DataArray>
      </PointData>
      <Points>
        <DataArray type="Float64" NumberOfComponents="3" format="binary">{}</DataArray>
      </Points>
      <Cells>
        <DataArray type="Int32" Name="connectivity" format="binary">{}</DataArray>
        <DataArray type="Int32" Name="offsets" format="binary">{}</DataArray>
        <DataArray type="UInt8" Name="types" format="ascii"> 5 </DataArray>
      </Cells>
    </Piece>
  </UnstructuredGrid>
</VTKFile>
)",
                                        encode(std::vector<int32_t>{-1, 2, 300000}),
                                        encode(std::vector<double>{0, 0, 0, 1.5, 0, 0, 0, 2.5, 0}),
                                        encode(std::vector<int32_t>{0, 1, 2}), encode(std::vector<int32_t>{3}));
    write_text_file(test_output_path("test_data_be.vtu"), xml);
    DynamicMesh m = io::read(test_output_path("test_data_be.vtu"));
    const auto& pts = std::get<std::vector<double>>(m.points);
    check(pts.size() == 9 && pts[3] == 1.5 && pts[7] == 2.5, "big endian points");
    check(get_data<int32_t>(m.point_data, "p") == std::vector<int32_t>{-1, 2, 300000}, "big endian point data");
    check(m.cell_blocks.size() == 1 &&
              std::get<std::vector<int64_t>>(m.cell_blocks[0].connectivity) == std::vector<int64_t>{0, 1, 2},
          "big endian connectivity");
}

// ---------------------------------------------------------------------------
// T10: FieldData round-trip; String arrays are skipped instead of failing
// ---------------------------------------------------------------------------
void test_field_data()
{
    DynamicMesh mesh = generate_primitive_mesh(elements::Tet).to_dynamic();
    mesh.field_data["TimeValue"] = Field{"TimeValue", 1, std::vector<double>{0.25}};
    mesh.field_data["steps"] = Field{"steps", 2, std::vector<int32_t>{1, 2, 3, 4}};
    for (const std::string& format : {"ascii", "binary", "appended"})
    {
        const std::string path = test_output_path("test_data_field_" + format + ".vtu");
        io::write(mesh, path, {{"format", format}});
        DynamicMesh back = io::read(path);
        check(back.field_data.size() == 2 &&
                  get_data<double>(back.field_data, "TimeValue") == std::vector<double>{0.25} &&
                  back.field_data.at("steps").num_components == 2 &&
                  get_data<int32_t>(back.field_data, "steps") == std::vector<int32_t>{1, 2, 3, 4},
              "field_data round-trip " + format);
    }

    const std::string xml = R"(<?xml version="1.0"?>
<VTKFile type="UnstructuredGrid" version="0.1" byte_order="LittleEndian">
  <UnstructuredGrid>
    <FieldData>
      <DataArray type="String" Name="label" NumberOfTuples="1" format="ascii"> 104 105 0 </DataArray>
    </FieldData>
    <Piece NumberOfPoints="3" NumberOfCells="1">
      <Points>
        <DataArray type="Float32" NumberOfComponents="3" format="ascii"> 0 0 0 1 0 0 0 1 0 </DataArray>
      </Points>
      <Cells>
        <DataArray type="Int32" Name="connectivity" format="ascii"> 0 1 2 </DataArray>
        <DataArray type="Int32" Name="offsets" format="ascii"> 3 </DataArray>
        <DataArray type="UInt8" Name="types" format="ascii"> 5 </DataArray>
      </Cells>
    </Piece>
  </UnstructuredGrid>
</VTKFile>
)";
    write_text_file(test_output_path("test_data_string.vtu"), xml);
    DynamicMesh m = io::read(test_output_path("test_data_string.vtu"));
    check(m.field_data.empty() && m.cell_blocks.size() == 1, "String arrays are skipped");
}

// ---------------------------------------------------------------------------
// T11: unsupported cells (quadratic tet) throw by default, are skipped on request
// ---------------------------------------------------------------------------
void test_skip_unsupported_cells()
{
    const std::string xml = R"(<?xml version="1.0"?>
<VTKFile type="UnstructuredGrid" version="0.1" byte_order="LittleEndian">
  <UnstructuredGrid>
    <Piece NumberOfPoints="10" NumberOfCells="2">
      <CellData>
        <DataArray type="Int32" Name="id" format="ascii"> 100 200 </DataArray>
      </CellData>
      <Points>
        <DataArray type="Float64" NumberOfComponents="3" format="ascii">
          0 0 0  1 0 0  0 1 0  0 0 1  .5 0 0  .5 .5 0  0 .5 0  0 0 .5  .5 0 .5  0 .5 .5
        </DataArray>
      </Points>
      <Cells>
        <DataArray type="Int32" Name="connectivity" format="ascii"> 0 1 2 3 4 5 6 7 8 9  0 1 2 </DataArray>
        <DataArray type="Int32" Name="offsets" format="ascii"> 10 13 </DataArray>
        <DataArray type="UInt8" Name="types" format="ascii"> 24 5 </DataArray>
      </Cells>
    </Piece>
  </UnstructuredGrid>
</VTKFile>
)";
    write_text_file(test_output_path("test_data_quadratic.vtu"), xml);
    bool threw = false;
    try
    {
        io::read(test_output_path("test_data_quadratic.vtu"));
    }
    catch (const std::runtime_error&)
    {
        threw = true;
    }
    check(threw, "unsupported cell type throws by default");

    DynamicMesh m = io::read(test_output_path("test_data_quadratic.vtu"), {{"skip_unsupported_cells", true}});
    check(m.cell_blocks.size() == 1 && m.cell_blocks[0].element_type == elements::Triangle,
          "unsupported cells skipped, the rest kept");
    check(get_data<int32_t>(m.cell_blocks[0].cell_data, "id") == std::vector<int32_t>{200},
          "cell data of skipped cells dropped");
}

// ---------------------------------------------------------------------------
// T12: every file in mesh_io/test_meshes is readable and round-trips
// ---------------------------------------------------------------------------
void test_test_meshes()
{
    const std::filesystem::path dir = std::filesystem::path(PROJECT_ROOT_DIR) / "mesh_io" / "test_meshes";
    if (!std::filesystem::exists(dir))
    {
        check(false, "test_meshes directory exists: " + dir.string());
        return;
    }

    auto cell_counts = [](const DynamicMesh& m) {
        std::vector<size_t> counts;
        for (const auto& b : m.cell_blocks)
        {
            counts.push_back(std::visit([](const auto& v) { return v.size(); }, b.connectivity) /
                             b.element_type.num_linear_nodes);
        }
        return counts;
    };

    size_t files = 0;
    for (const auto& entry : std::filesystem::recursive_directory_iterator(dir))
    {
        if (entry.path().extension() != ".vtu")
        {
            continue;
        }
        ++files;
        const std::string name = std::filesystem::relative(entry.path(), dir).generic_string();
        try
        {
            DynamicMesh m = io::read(entry.path().string(), {{"skip_unsupported_cells", true}});
            io::write(m, test_output_path("test_meshes_roundtrip.vtu"), {{"format", "appended"}, {"compress", true}});
            DynamicMesh back = io::read(test_output_path("test_meshes_roundtrip.vtu"));
            const bool same = back.points == m.points && cell_counts(back) == cell_counts(m) &&
                              back.point_data.size() == m.point_data.size() &&
                              back.field_data.size() == m.field_data.size();
            check(same, "test mesh round-trip " + name);
        }
        catch (const std::exception& e)
        {
            check(false, "test mesh " + name + ": " + e.what());
        }
    }
    check(files > 0, "test meshes found");
}

// ---------------------------------------------------------------------------
// T13: point / cell data values match the RangeMin / RangeMax that VTK wrote
//      into the test meshes (L2 norm range for multi-component arrays). This
//      checks the values independently of mesh_io's writer.
// ---------------------------------------------------------------------------
struct Range
{
    double lo = std::numeric_limits<double>::infinity();
    double hi = -std::numeric_limits<double>::infinity();
    void add(double v)
    {
        if (std::isfinite(v))
        {
            lo = std::min(lo, v);
            hi = std::max(hi, v);
        }
    }
    bool valid() const
    {
        return lo <= hi;
    }
};

void add_field_range(Range& r, const Field& f)
{
    std::visit(
        [&](const auto& values) {
            using T = typename std::decay_t<decltype(values)>::value_type;
            if constexpr (!std::is_arithmetic_v<T>)
            {
                return;
            }
            else
            {
                const size_t n = f.num_components;
                for (size_t t = 0; n > 0 && (t + 1) * n <= values.size(); ++t)
                {
                    if (n == 1)
                    {
                        r.add(double(values[t]));
                        continue;
                    }
                    double sq = 0.0;
                    for (size_t c = 0; c < n; ++c)
                    {
                        sq += double(values[t * n + c]) * double(values[t * n + c]);
                    }
                    r.add(std::sqrt(sq));
                }
            }
        },
        f.data);
}

void test_data_ranges()
{
    const std::filesystem::path dir = std::filesystem::path(PROJECT_ROOT_DIR) / "mesh_io" / "test_meshes";
    size_t checked = 0;
    for (const auto& entry : std::filesystem::recursive_directory_iterator(dir))
    {
        if (entry.path().extension() != ".vtu")
        {
            continue;
        }
        const std::string name = std::filesystem::relative(entry.path(), dir).generic_string();

        // Expected ranges from the XML attributes (union over pieces).
        // Raw appended data is not XML: parse only the part before it.
        std::ifstream in(entry.path(), std::ios::binary);
        std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        if (const size_t cut = text.find("<AppendedData"); cut != std::string::npos)
        {
            text = text.substr(0, cut) + "</VTKFile>";
        }
        pugi::xml_document doc;
        if (!doc.load_string(text.c_str()))
        {
            continue;
        }
        std::map<std::string, Range> expected; // "point:<name>" / "cell:<name>"
        for (auto piece : doc.select_nodes("//Piece"))
        {
            for (const char* section : {"PointData", "CellData"})
            {
                for (auto arr : piece.node().child(section).children("DataArray"))
                {
                    const std::string lo = arr.attribute("RangeMin").as_string();
                    const std::string hi = arr.attribute("RangeMax").as_string();
                    if (lo.empty() || hi.empty())
                    {
                        continue;
                    }
                    Range& r = expected[std::string(section[0] == 'P' ? "point:" : "cell:") +
                                        arr.attribute("Name").as_string()];
                    r.add(std::stod(lo));
                    r.add(std::stod(hi));
                }
            }
        }
        if (expected.empty())
        {
            continue;
        }

        DynamicMesh m;
        try
        {
            m = io::read(entry.path().string()); // all cells must be supported to compare cell data
        }
        catch (const std::exception&)
        {
            continue;
        }
        for (const auto& [key, want] : expected)
        {
            Range got;
            const bool is_point = key.starts_with("point:");
            const std::string field = key.substr(is_point ? 6 : 5);
            if (is_point)
            {
                if (auto it = m.point_data.find(field); it != m.point_data.end())
                {
                    add_field_range(got, it->second);
                }
            }
            else
            {
                for (const auto& b : m.cell_blocks)
                {
                    if (auto it = b.cell_data.find(field); it != b.cell_data.end())
                    {
                        add_field_range(got, it->second);
                    }
                }
            }
            const double tol = 1e-5 * std::max({1.0, std::abs(want.lo), std::abs(want.hi)});
            const bool ok = got.valid() && std::abs(got.lo - want.lo) <= tol && std::abs(got.hi - want.hi) <= tol;
            if (!ok)
            {
                std::println(std::cerr, "  {} {}: expected [{}, {}], got [{}, {}]", name, key, want.lo, want.hi, got.lo,
                             got.hi);
            }
            check(ok, std::format("data range {} {}", name, key));
            ++checked;
        }
    }
    check(checked > 0, "data ranges: VTK range attributes found");
}

// ---------------------------------------------------------------------------
// T14: multi-block (> 32 KiB) compressed VTU encodes payload as one base64
//      stream (no mid-payload '=' padding characters)
// ---------------------------------------------------------------------------
void test_large_compressed_base64()
{
    const size_t n = 4000; // 4000 * 3 * 8 = 96000 bytes -> 3 zlib blocks
    DynamicMesh mesh;
    std::vector<double> pts(n * 3);
    for (size_t i = 0; i < pts.size(); ++i)
    {
        pts[i] = std::sin(static_cast<double>(i) * 0.13);
    }
    mesh.points = std::move(pts);

    DynamicMesh::CellBlock blk;
    blk.name = "Tet_block";
    blk.element_type = elements::Tet;
    std::vector<int64_t> conn(n);
    for (size_t i = 0; i < n; ++i)
    {
        conn[i] = static_cast<int64_t>(i);
    }
    blk.connectivity = std::move(conn);
    mesh.cell_blocks.push_back(std::move(blk));

    const std::string path = test_output_path("test_large_comp.vtu");
    io::write(mesh, path, {{"format", "binary"}, {"compress", true}});

    // Check XML Points DataArray: header (3 + 3 = 6 uint32 = 24 bytes -> 32 b64 chars, no '='),
    // followed by one single base64 payload (at most trailing '=' at the very end).
    pugi::xml_document doc;
    check(doc.load_file(path.c_str()), "large compressed: XML parses");
    std::string b64 = doc.select_node("//Points/DataArray").node().child_value();
    std::erase_if(b64, [](unsigned char c) { return std::isspace(c); });
    const size_t header_chars = 32; // 24 bytes -> 32 base64 chars
    const std::string_view payload = std::string_view(b64).substr(header_chars);
    const size_t first_pad = payload.find('=');
    const bool no_mid_padding = (first_pad == std::string_view::npos) || (first_pad >= payload.size() - 2);
    check(no_mid_padding && payload.size() % 4 == 0, "large compressed: payload is one contiguous base64 stream");

    DynamicMesh back = io::read(path);
    check(back.points == mesh.points, "large compressed: points round-trip");
}

// ---------------------------------------------------------------------------
// T15: to_vtk_order() / from_vtk_order() and unknown format error message
// ---------------------------------------------------------------------------
void test_node_order_and_registry()
{
    using namespace elements;
    for (ElementType el : {Point, Line, Triangle, Quad, Tet, Pyramid, Wedge, Hex})
    {
        auto perm = to_vtk_order(el);
        bool ok = perm.size() == el.num_linear_nodes;
        for (size_t k = 0; ok && k < perm.size(); ++k)
        {
            ok = perm[static_cast<size_t>(perm[k])] == static_cast<int>(k);
        }
        check(ok, "to_vtk_order involution: " + el.get_friendly_name());
    }
    check(needs_vtk_reorder(Quad) && needs_vtk_reorder(Pyramid) && needs_vtk_reorder(Hex) &&
              !needs_vtk_reorder(Triangle) && !needs_vtk_reorder(Tet) && !needs_vtk_reorder(Wedge),
          "needs_vtk_reorder flags");

    bool clear_err = false;
    try
    {
        (void)io::read("nonexistent.nope");
    }
    catch (const std::runtime_error& e)
    {
        const std::string msg = e.what();
        clear_err = msg.find("nope") != std::string::npos && msg.find("No reader registered") != std::string::npos;
    }
    check(clear_err, "unregistered extension throws clear runtime_error");
}

} // namespace

int run_vtu_tests()
{
    for (const std::string& format : {"ascii", "binary", "appended"})
    {
        test_datatype_roundtrip(format, false);
        test_datatype_roundtrip(format, true);
        test_datatype_roundtrip(format, false, "UInt64");
        test_datatype_roundtrip(format, true, "UInt64");
    }
    test_multicomponent_data();
    test_complex_data();
    test_multipiece();
    test_decomposition();
    test_polygon_triangulated();
    test_ascii_nan_inf();
    test_raw_appended_uint64();
    test_big_endian();
    test_field_data();
    test_skip_unsupported_cells();
    test_test_meshes();
    test_data_ranges();
    test_large_compressed_base64();
    test_node_order_and_registry();

    if (g_failures > 0)
    {
        std::println("{} data I/O checks failed", g_failures);
    }
    else
    {
        std::println("All data I/O checks passed");
    }
    return g_failures;
}

} // namespace mesh_tools::test
