#pragma once
// Docstrings and typed signatures of the mesh_io Python module (module.cpp). The signatures
// (nb::sig) are what help() and the .pyi stubs show; keep their parameter names and defaults in
// sync with the nb::arg()s of the bindings.

// Types used in the signatures (stubgen imports the modules they name).
#define MIO_PATH "str | os.PathLike[str]"
#define MIO_ARRAY "numpy.typing.ArrayLike"
#define MIO_NDARRAY "numpy.typing.NDArray[typing.Any]"
#define MIO_POINTS "numpy.typing.NDArray[numpy.floating]"
#define MIO_CONN "numpy.typing.NDArray[numpy.integer]"
#define MIO_CELLS                                                                                                      \
    "typing.Sequence[CellBlock | tuple[str, numpy.typing.ArrayLike]] | typing.Mapping[str, numpy.typing.ArrayLike]"
#define MIO_FIELDS "typing.Mapping[str, numpy.typing.ArrayLike]"
#define MIO_CELL_FIELDS "typing.Mapping[str, typing.Sequence[numpy.typing.ArrayLike | None]]"
#define MIO_OPTS "**kwargs: bool | int | float | str | None"

namespace mesh_io_doc
{

inline constexpr const char* module = R"(Fast mesh reading and writing, a drop-in replacement for meshio.

    import mesh_io
    mesh = mesh_io.read("part.vtu")
    print(mesh)                                   # points, cell blocks, fields
    mesh.point_data["T"] = temperature            # NumPy arrays, any number of components
    mesh_io.write("part.msh", mesh)               # format from the extension

Formats (chosen by the file extension, or by ``file_format``):

    vtu                VTK XML unstructured grid
    vtk                legacy VTK
    pvd                ParaView collection of .vtu files (time series)
    e, exo, ex2, g, gen, exodus
                       Exodus II (time series)
    msh                Gmsh 4.1 and 2.2 (file_format: gmsh, gmsh41, gmsh22)
    stl                STL (ASCII or binary)
    obj                Wavefront OBJ

Read options (keyword arguments of read(), read_time_series(), TimeSeriesReader):

    skip_unsupported_cells=False   drop cells of unsupported types (polygons, polyhedra,
                                   higher order) instead of raising (vtu, vtk, msh, Exodus)
    merge_complex=False            merge <name>_real / <name>_imag arrays into complex ones
    step=0                         time step a single-mesh read() takes from a time series
                                   (Exodus, pvd; -1: the last one)
    group_vectors=True             Exodus: join <name>X/Y/Z, <name>_x/_y/_z and <name>_0/_1/...
                                   variables into one multi-component field

Write options (keyword arguments of write(), Mesh.write(), write_time_series(),
TimeSeriesWriter):

    binary=True                    binary or ASCII (vtu, vtk, msh, stl)
    format="binary"                vtu: "ascii", "binary" (inline base64) or "appended";
                                   vtk / msh / stl: "ascii" or "binary"
    compression=None               vtu: "zlib" (or True) for compressed binary data
    header_type="UInt32"           vtu: "UInt64" for arrays over 4 GB
    use_pixel_voxel=False          vtu: axis-aligned quads / hexes as VTK_PIXEL / VTK_VOXEL
    version="4.1"                  msh: "4.1" or "2.2"
    compression_level=0            Exodus: NetCDF-4 zlib level 0 - 9
    title="mesh_io"                Exodus: the file title
    time=0.0                       Exodus, pvd: the time of the data of a single-mesh write()

Node order: ``CellBlock.data``, ``Mesh.cells_dict`` and the constructors use the VTK /
meshio node order. ``CellBlock.connectivity`` is mesh_io's internal order (zero copy), see
to_vtk_order().

Data are shared, not copied, where possible: points, connectivity and fields come back as
NumPy views into the mesh (they stay valid while the mesh lives); assigning an array copies
it into the mesh.)";

// ------------------------------------------------------------------------------- functions

inline constexpr const char* read = R"(Reads a mesh file.

Parameters
----------
filepath : str or path-like
    The file; its extension selects the format (see ``help(mesh_io)`` for the list).
file_format : str, optional
    The format when the extension is missing or misleading, e.g. ``"vtu"`` or ``"gmsh22"``.
**kwargs
    Read options: ``skip_unsupported_cells``, ``merge_complex``, ``step`` (time series),
    ``group_vectors`` (Exodus); see ``help(mesh_io)``.

Returns
-------
Mesh

Examples
--------
>>> mesh = mesh_io.read("result.exo", step=-1)          # the last time step
>>> mesh = mesh_io.read("model.vtu", skip_unsupported_cells=True)
)";

inline constexpr const char* write = R"(Writes a mesh to a file.

Accepts meshio's argument order ``write(filename, mesh)`` and also ``write(mesh, filename)``.

Parameters
----------
filename : str or path-like
    The file; its extension selects the format (see ``help(mesh_io)``).
mesh : Mesh
file_format : str, optional
    The format when the extension does not tell, e.g. ``"vtu"`` or ``"gmsh22"``.
**kwargs
    Write options, e.g. ``binary=False``, ``compression="zlib"`` (vtu), ``version="2.2"``
    (msh), ``compression_level=4`` (Exodus); see ``help(mesh_io)``.

Examples
--------
>>> mesh_io.write("out.vtu", mesh, compression="zlib")
>>> mesh_io.write("out.msh", mesh, version="2.2", binary=False)
)";

inline constexpr const char* write_points_cells = R"(Writes points and cells to a file without building a Mesh first (as in meshio).

Parameters
----------
filename : str or path-like
points : array_like, shape (n, 2) or (n, 3)
cells : list of (cell_type, connectivity) or of CellBlock, or dict cell_type -> connectivity
    Connectivity in VTK / meshio node order, e.g. ``[("tetra", tets), ("triangle", tris)]``.
point_data : dict of str -> array_like, optional
cell_data : dict of str -> list of array_like, optional
    One array per cell block.
field_data : dict of str -> array_like, optional
file_format : str, optional
**kwargs
    Write options, see ``help(mesh_io)``.
)";

inline constexpr const char* read_time_series = R"(Reads all time steps of a file into memory.

For large files, TimeSeriesReader reads one step at a time instead.

Parameters
----------
filepath : str or path-like
    An Exodus II (.e, .exo, ...) or ParaView .pvd file.
file_format : str, optional
**kwargs
    Read options (``skip_unsupported_cells``, ``merge_complex``, ``group_vectors``).

Returns
-------
TimeSeries
    The mesh (points and cells, stored once) and its time steps.
)";

inline constexpr const char* write_time_series = R"(Writes a TimeSeries to a file (Exodus II or .pvd).

Accepts ``write_time_series(filename, ts)`` and ``write_time_series(ts, filename)``.

Parameters
----------
filename : str or path-like
ts : TimeSeries
file_format : str, optional
**kwargs
    Write options, e.g. ``compression_level=4`` (Exodus); see ``help(mesh_io)``.
)";

inline constexpr const char* to_vtk_order = R"(The node permutation from mesh_io's internal order to VTK / meshio order.

``CellBlock.connectivity[:, to_vtk_order(t)]`` equals ``CellBlock.data``. For most cell types
the orders agree (the identity); quads, pyramids, wedges and hexahedra differ (mesh_io lists
their nodes like a tensor product, a quad as 0-1-3-2 around).

Parameters
----------
cell_type : str
    A meshio cell type name, e.g. ``"quad"`` or ``"hexahedron"``.

Returns
-------
list of int
)";

// ------------------------------------------------------------------------------------ Mesh

inline constexpr const char* Mesh = R"(An unstructured mesh: points, cell blocks and data fields (meshio compatible).

Cells are grouped into blocks of one cell type each (``mesh.cells``). Point data hold one
value (or vector, tensor) per point, cell data one array per cell block, field data any
arrays of the whole mesh.

Examples
--------
>>> mesh = mesh_io.Mesh(points, [("tetra", tets)], point_data={"T": temperature})
>>> mesh.cells_dict["tetra"]         # (n, 4) connectivity
>>> mesh.point_data["T"][:5]
)";

inline constexpr const char* Mesh_init = R"(Creates a mesh, as meshio.Mesh does.

Parameters
----------
points : array_like, shape (n, 2) or (n, 3)
    Coordinates (2D points get z = 0); float32 stays float32, everything else becomes float64.
cells : list of (cell_type, connectivity) or of CellBlock, or dict cell_type -> connectivity
    Connectivity in VTK / meshio node order, e.g. ``[("triangle", tris), ("quad", quads)]``.
point_data : dict of str -> array_like, optional
    One entry per point; shape (n,) or (n, components).
cell_data : dict of str -> list of array_like, optional
    For each name one array per cell block (``None`` for blocks without it).
field_data : dict of str -> array_like, optional
)";

inline constexpr const char* Mesh_points = "(n, 3) point coordinates (float32 or float64), a view into the mesh.";
inline constexpr const char* Mesh_num_points = "The number of points.";
inline constexpr const char* Mesh_cells =
    "The cell blocks (meshio's name for cell_blocks). Assign a list of (cell_type, connectivity) or a dict "
    "to replace them.";
inline constexpr const char* Mesh_cell_blocks =
    "The cell blocks, live references into the mesh. add_cells() and remove_cell_block() may move the blocks: "
    "get them again afterwards.";
inline constexpr const char* Mesh_cells_dict =
    "dict cell_type -> connectivity in VTK / meshio node order (blocks of the same type concatenated).";
inline constexpr const char* Mesh_get_cells_type = R"(The connectivity of all cells of one type (VTK / meshio node order).

Parameters
----------
cell_type : str
    e.g. ``"triangle"``, ``"tetra"``.

Returns
-------
ndarray, shape (num_cells, nodes_per_cell)
    Empty (0 rows) when the mesh has no such cells.
)";
inline constexpr const char* Mesh_get_cell_data = R"(One cell field for all cells of one type.

Parameters
----------
name : str
    The field.
cell_type : str
    e.g. ``"tetra"``.

Returns
-------
ndarray
    The blocks of that type concatenated.

Raises
------
KeyError
    When no block of that type has the field.
)";
inline constexpr const char* Mesh_add_cells = R"(Appends a cell block.

Parameters
----------
type : str
    The cell type, e.g. ``"triangle"``.
connectivity : array_like, shape (num_cells, nodes_per_cell)
    Point indices, in VTK / meshio node order unless ``internal_order``.
name : str, optional
    The block name (written to formats with named blocks, e.g. Exodus).
internal_order : bool, default False
    The connectivity is in mesh_io's internal order (see to_vtk_order()).
)";
inline constexpr const char* Mesh_remove_cell_block = R"(Removes the cell block at ``index`` (with its cell data).)";
inline constexpr const char* Mesh_point_data =
    "Point fields: a dict-like view name -> array (n,) or (n, components). Assigning an array copies it in; "
    "assigning a dict replaces all.";
inline constexpr const char* Mesh_cell_data =
    "Cell fields, as in meshio: a dict-like view name -> list with one array per cell block.";
inline constexpr const char* Mesh_cell_data_dict =
    "Cell fields grouped by cell type, as in meshio: dict name -> dict cell_type -> array.";
inline constexpr const char* Mesh_field_data =
    "Fields of the whole mesh (not per point or cell): a dict-like view name -> array.";
inline constexpr const char* Mesh_copy = "A deep copy (points, cells and all data).";
inline constexpr const char* Mesh_merge_complex =
    "Merges array pairs '<name>_real' / '<name>_imag' into complex arrays '<name>' (point, cell and field data).";
inline constexpr const char* Mesh_write = R"(Writes the mesh to a file; the same as mesh_io.write(filepath, mesh, ...).

Parameters
----------
filepath : str or path-like
file_format : str, optional
**kwargs
    Write options, see ``help(mesh_io)``.
)";

// ------------------------------------------------------------------------------- CellBlock

inline constexpr const char* CellBlock = R"(Cells of one type: their connectivity and cell data.

Obtained from ``Mesh.cells`` (live: changes go into the mesh) or created for the Mesh
constructor.
)";
inline constexpr const char* CellBlock_init = R"(Creates a cell block.

Parameters
----------
cell_type : str
    e.g. ``"triangle"``, ``"tetra"``, ``"hexahedron"``.
data : array_like, shape (num_cells, nodes_per_cell)
    Point indices in VTK / meshio node order.
name : str, optional
)";
inline constexpr const char* CellBlock_name = "The block name (Exodus element block names, Gmsh physical names).";
inline constexpr const char* CellBlock_type = "The meshio cell type name, e.g. 'triangle' (as meshio's CellBlock.type).";
inline constexpr const char* CellBlock_element_type = "mesh_io's name of the cell type, e.g. 'Triangle3'.";
inline constexpr const char* CellBlock_meshio_type = "The meshio cell type name (the same as type).";
inline constexpr const char* CellBlock_dim = "The dimension of the cells: 0 (vertex), 1 (line), 2 (surface) or 3 (volume).";
inline constexpr const char* CellBlock_nodes_per_cell = "The number of nodes of each cell.";
inline constexpr const char* CellBlock_num_cells = "The number of cells.";
inline constexpr const char* CellBlock_data =
    "(num_cells, nodes_per_cell) connectivity in VTK / meshio node order (a copy where the orders differ). "
    "Assigning replaces the cells and keeps the cell data.";
inline constexpr const char* CellBlock_connectivity =
    "(num_cells, nodes_per_cell) connectivity in mesh_io's internal node order: a view, no copy (quads, "
    "pyramids, wedges and hexahedra differ from VTK order, see to_vtk_order()). Use data for VTK / meshio order.";
inline constexpr const char* CellBlock_cell_data = "The cell fields of this block: a dict-like view name -> array.";

// --------------------------------------------------------------------------- data mappings

inline constexpr const char* FieldMap =
    "A dict-like view name -> NumPy array (point, cell block or field data). Items are views into the mesh; "
    "assigning an array copies it in.";
inline constexpr const char* CellDataMap =
    "meshio's cell_data: a dict-like view name -> list with one array per cell block. Assigning a list copies "
    "the arrays in (None: the block has no such field).";
inline constexpr const char* StepCellDataMap =
    "The cell data of a TimeStep: a dict-like view name -> list with one array per cell block.";
inline constexpr const char* map_get = "The item, or ``default`` if there is none.";
inline constexpr const char* map_update = "Copies the items of a dict (or another FieldMap) in.";
inline constexpr const char* map_clear = "Removes all items.";
inline constexpr const char* map_to_dict = "A plain dict with the same items (the arrays are still views).";

// ---------------------------------------------------------------------------- time series

inline constexpr const char* TimeStep = R"(The data of one time step: point, cell and field data at one time.

The geometry is not part of it; it belongs to the TimeSeries (or the file).
)";
inline constexpr const char* TimeStep_init = R"(Creates a time step.

Parameters
----------
time : float
point_data : dict of str -> array_like, optional
cell_data : dict of str -> list of array_like, optional
    One array per cell block.
field_data : dict of str -> array_like, optional
)";
inline constexpr const char* TimeStep_time = "The time of the step.";
inline constexpr const char* TimeStep_merge_complex =
    "Merges array pairs '<name>_real' / '<name>_imag' into complex arrays '<name>'.";

inline constexpr const char* TimeSeries = R"(A mesh with several time steps of data (points and cells stored once).

Examples
--------
>>> ts = mesh_io.read_time_series("result.exo")
>>> ts.times
>>> ts.apply_step(3)                 # step 3's data onto ts.mesh
>>> ts.mesh.point_data["u"]
)";
inline constexpr const char* TimeSeries_init = R"(Creates a time series.

Parameters
----------
mesh : Mesh
    Points and cells (the mesh's own data are not part of any step).
steps : list of TimeStep, optional
)";
inline constexpr const char* TimeSeries_mesh = "The geometry (points and cell blocks) shared by all steps.";
inline constexpr const char* TimeSeries_steps = "The time steps (live references).";
inline constexpr const char* TimeSeries_num_steps = "The number of time steps.";
inline constexpr const char* TimeSeries_times = "The time of each step.";
inline constexpr const char* TimeSeries_add_step = R"(Appends a time step.

Parameters
----------
time : float
point_data : dict of str -> array_like, optional
cell_data : dict of str -> list of array_like, optional
    One array per cell block of ``mesh``.
field_data : dict of str -> array_like, optional
)";
inline constexpr const char* TimeSeries_apply_step =
    "Copies the data of step ``index`` (0-based) onto ``mesh``, replacing its point, cell and field data.";
inline constexpr const char* TimeSeries_merge_complex =
    "Merges array pairs '<name>_real' / '<name>_imag' into complex arrays in every step.";
inline constexpr const char* TimeSeries_write = R"(Writes the series to a file (Exodus II or .pvd); see write_time_series().

Parameters
----------
filepath : str or path-like
file_format : str, optional
**kwargs
    Write options, see ``help(mesh_io)``.
)";

inline constexpr const char* TimeSeriesReader = R"(Reads a time series one step at a time (random access), as meshio's TimeSeriesReader.

Only the requested steps are read: suited to results larger than the memory.

Examples
--------
>>> with mesh_io.TimeSeriesReader("result.exo") as reader:
...     mesh = reader.read_mesh()
...     for k in range(reader.num_steps):
...         step = reader.read_step(k)
...         print(step.time, step.point_data["u"].max())
)";
inline constexpr const char* TimeSeriesReader_init = R"(Opens a time-series file (Exodus II or .pvd).

Parameters
----------
filepath : str or path-like
file_format : str, optional
**kwargs
    Read options (``skip_unsupported_cells``, ``merge_complex``, ``group_vectors``).
)";
inline constexpr const char* reader_close = "Closes the file (also done by ``with`` and when the reader is deleted).";
inline constexpr const char* TimeSeriesReader_num_steps = "The number of time steps in the file.";
inline constexpr const char* TimeSeriesReader_times = "The time of each step.";
inline constexpr const char* TimeSeriesReader_read_mesh = "The geometry: a Mesh with points and cell blocks, without data.";
inline constexpr const char* TimeSeriesReader_read_points_cells =
    "meshio compatible: (points, cells) of the geometry.";
inline constexpr const char* TimeSeriesReader_read_step = "Reads step ``index`` (0-based).";
inline constexpr const char* TimeSeriesReader_read_data =
    "meshio compatible: (time, point_data, cell_data) of step ``index`` (0-based), as dicts.";

inline constexpr const char* TimeSeriesWriter = R"(Writes a time series step by step, as meshio's TimeSeriesWriter.

Write the geometry first (write_mesh() or write_points_cells()), then the steps.

Examples
--------
>>> with mesh_io.TimeSeriesWriter("result.exo", compression_level=1) as writer:
...     writer.write_mesh(mesh)
...     for t, u in zip(times, solutions):
...         writer.write_data(t, point_data={"u": u})
)";
inline constexpr const char* TimeSeriesWriter_init = R"(Creates a time-series file (Exodus II or .pvd).

Parameters
----------
filepath : str or path-like
file_format : str, optional
**kwargs
    Write options, e.g. ``compression_level=4`` (Exodus); see ``help(mesh_io)``.
)";
inline constexpr const char* writer_close = "Finishes and closes the file (also done by ``with``).";
inline constexpr const char* TimeSeriesWriter_write_mesh = "Writes the geometry (points and cell blocks; the mesh's data are not written).";
inline constexpr const char* TimeSeriesWriter_write_points_cells =
    "meshio compatible: writes the geometry from points and cells (as for Mesh()).";
inline constexpr const char* TimeSeriesWriter_write_step = "Appends a time step.";
inline constexpr const char* TimeSeriesWriter_write_data = R"(Appends a time step (meshio compatible).

Parameters
----------
time : float
point_data : dict of str -> array_like, optional
cell_data : dict of str -> list of array_like, optional
    One array per cell block.
field_data : dict of str -> array_like, optional
)";

} // namespace mesh_io_doc
