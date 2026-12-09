"""MCP server exposing mesh_bem to AI assistants (and anything else speaking MCP).

Run with:   python -m mesh_bem.mcp_server            (stdio transport)

Every tool is a thin wrapper around the command layer (the same as the `mesh_bem` command
line tool), so the arguments mirror the CLI options. Files are read and written relative
to the server's working directory (or the directory in MESH_BEM_MCP_ROOT); paths may not
leave it.
"""

import json
import os

from mcp.server.mcpserver import MCPServer

import mesh_bem

ROOT = os.path.abspath(os.environ.get("MESH_BEM_MCP_ROOT", os.getcwd()))

server = MCPServer(
    name="mesh_bem",
    instructions=(
        "Boundary element solvers: 2D/3D eddy currents in the frequency domain, scalar transmission "
        "problems (Laplace/Helmholtz) on multi-domain surface meshes (VTU). Generate or read a mesh, "
        "inspect it with mesh_info (domains, genus), then run a solver; results are written as VTU "
        "and summarised as JSON."
    ),
)


def _path(p):
    full = os.path.abspath(os.path.join(ROOT, p))
    if os.path.commonpath([full, ROOT]) != ROOT:
        raise ValueError(f"path {p!r} leaves the working directory {ROOT}")
    return full


def _run(command, options):
    for key in ("mesh", "out", "grid"):
        if key in options:
            options[key] = _path(options[key])
    return mesh_bem.run(command, **options)


@server.tool()
def mesh_info(mesh: str) -> dict:
    """Statistics of a boundary mesh (VTU): cell counts, domains and their enclosed
    volume/area, orientation, connected components with closedness and genus."""
    return _run("info", {"mesh": mesh})


@server.tool()
def generate_mesh(shape: str, out: str, params: dict | None = None) -> dict:
    """Generate a test mesh. shape: sphere, cubesphere, torus, box, circle, annulus,
    rectangle. params (optional): radius, level, n, R, r, nu, nv, center ([x,y,z]),
    size ([x,y,z]), inner_radius, quads, mixed, inside, outside."""
    options = dict(params or {})
    options.update(shape=shape, out=out)
    return _run("generate", options)


@server.tool()
def solve_eddy2d(mesh: str, frequency: float, conductors: list[str], out: str = "eddy2d.vtu",
                 uniform_B: list[float] | None = None, line_currents: list[list[float]] | None = None,
                 hmatrix: bool = False) -> dict:
    """2D eddy currents (currents along z). conductors: strings like
    'domain=1,sigma=5.8e7,mu_r=1,current=1' (or voltage=...). Returns current, voltage,
    impedance (R, L per metre) and losses per conductor."""
    options = dict(mesh=mesh, frequency=frequency, conductor=conductors, out=out, hmatrix=hmatrix)
    if uniform_B:
        options["uniform_B"] = uniform_B
    if line_currents:
        options["line_current"] = line_currents
    return _run("eddy2d", options)


@server.tool()
def solve_eddy3d(mesh: str, frequency: float, conductors: list[str], out: str = "eddy3d.vtu",
                 uniform_H: list[float] | None = None, coils: list[list[float]] | None = None,
                 probes: list[list[float]] | None = None, receivers: list[list[float]] | None = None,
                 hmatrix: bool = False, profile: bool = False) -> dict:
    """3D eddy currents in conductors (surface mesh, domain ids per side). conductors:
    'domain=1,sigma=5.8e7,mu_r=1' (add ',impedance=1' for the surface impedance condition when
    the skin depth is much smaller than the conductor: much faster). Sources: uniform_H [hx,hy,hz] and/or coils
    [cx,cy,cz,ax,ay,az,radius,current]. Conductors with holes (rings) are handled through
    cohomology (one net current per handle). Returns losses, handle currents, probes."""
    options = dict(mesh=mesh, frequency=frequency, conductor=conductors, out=out, hmatrix=hmatrix,
                   profile=profile)
    if uniform_H:
        options["uniform_H"] = uniform_H
    if coils:
        options["coil"] = coils
    if probes:
        options["probe"] = probes
    if receivers:
        options["receiver"] = receivers
    return _run("eddy3d", options)


@server.tool()
def evaluate_eddy3d(result: str, probes: list[list[float]] | None = None,
                    receivers: list[list[float]] | None = None, field_grid: str | None = None,
                    grid_origin: list[float] | None = None, grid_u: list[float] | None = None,
                    grid_v: list[float] | None = None, grid_n: int = 60) -> dict:
    """Evaluate a saved 3D eddy current result (the VTU written by solve_eddy3d) without
    solving again: probes [x,y,z] give H, B, A (air) or E, J (conductor); receivers
    [cx,cy,cz,ax,ay,az,radius] give the flux and EMF of circular receiver coils;
    field_grid writes a planar grid VTU (origin + grid_u, grid_v)."""
    options = dict(result=_path(result))
    if probes:
        options["probe"] = probes
    if receivers:
        options["receiver"] = receivers
    if field_grid:
        options.update(field_grid=_path(field_grid), grid_origin=grid_origin, grid_u=grid_u, grid_v=grid_v,
                       grid_n=grid_n)
    return mesh_bem.run("evaluate", **options)


@server.tool()
def solve_transmission(mesh: str, domains: list[str], out: str = "transmission.vtu",
                       uniform: list[float] | None = None, point_sources: list[list[float]] | None = None,
                       source_domain: int = 0) -> dict:
    """Scalar transmission problem -div(alpha grad u) - alpha k^2 u = 0 on all domains.
    domains: 'id=0,alpha=1,k=0,k_im=0'. Excitation: uniform gradient g (u_inc = g.x) or
    point sources (fundamental solution) in source_domain."""
    options = dict(mesh=mesh, domain=domains, out=out, source_domain=source_domain)
    if uniform:
        options["uniform"] = uniform
    if point_sources:
        options["point_source"] = point_sources
    return _run("transmission", options)


@server.tool()
def usage() -> str:
    """The command line help (all options of all commands)."""
    return mesh_bem.help()


def main():
    server.run()


if __name__ == "__main__":
    main()
