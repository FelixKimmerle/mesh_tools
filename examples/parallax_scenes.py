#!/usr/bin/env python3
"""Scenes to look around in with the parallax view (mesh_viewer, key P).

    python examples/parallax_scenes.py [everest] [stuttgart] [induction] [-o DIR]

writes DIR/<name>.vtu (default: tmp/scenes) and downloads open data for the first two:

  everest    the terrain around Mount Everest
  stuttgart  the center of Stuttgart: terrain and buildings
  induction  eddy currents in a copper ring and a sphere above a coil, with the magnetic field (mesh_bem)

    mesh_viewer tmp/scenes/stuttgart.vtu --color height --view -z --parallax

Terrain: Terrain Tiles on AWS (https://registry.opendata.aws/terrain-tiles/), from SRTM, EU-DEM and others:
https://github.com/tilezen/joerd/blob/master/docs/attribution.md
Buildings: (c) OpenStreetMap contributors, ODbL (https://www.openstreetmap.org/copyright)
Needs numpy and, for the terrain, Pillow.
"""

import argparse
import io
import json
import math
import os
import sys
import urllib.parse
import urllib.request

import numpy as np

build = os.path.join(os.path.dirname(__file__), "..", "build", "nob", "release", "python")
if os.path.isdir(build):
    sys.path.insert(0, os.path.abspath(build))

import mesh_io  # noqa: E402

EARTH = 6378137.0  # m


def download(url, data=None):
    request = urllib.request.Request(url, data=data, headers={"User-Agent": "mesh-tools-example"})
    with urllib.request.urlopen(request, timeout=90) as response:
        return response.read()


# --- terrain ---------------------------------------------------------------------------------------


class Terrain:
    """Heights around (lat, lon) from the tiles of one zoom level; x east, y north, z up, meters."""

    def __init__(self, lat, lon, half_width, half_height, zoom):
        from PIL import Image

        self.lat, self.lon = lat, lon
        self.scale = 256 * 2**zoom / (2 * math.pi * EARTH)  # pixels per meter of the web map
        self.stretch = math.cos(math.radians(lat))  # real meters per meter of the web map
        x0, y0 = self._pixel(np.array([-half_width]), np.array([half_height]))
        x1, y1 = self._pixel(np.array([half_width]), np.array([-half_height]))
        tx0, ty0, tx1, ty1 = (int(v[0] // 256) for v in (x0 - 2, y0 - 2, x1 + 2, y1 + 2))
        rows = []
        for ty in range(ty0, ty1 + 1):
            row = []
            for tx in range(tx0, tx1 + 1):
                url = f"https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{zoom}/{tx}/{ty}.png"
                rgb = np.asarray(Image.open(io.BytesIO(download(url))).convert("RGB"), dtype=float)
                row.append(rgb[..., 0] * 256 + rgb[..., 1] + rgb[..., 2] / 256 - 32768)
            rows.append(np.hstack(row))
        self.heights = np.vstack(rows)
        self.origin = (tx0 * 256, ty0 * 256)

    def local(self, lat, lon):
        """Meters east and north of the center."""
        north = lambda a: EARTH * np.log(np.tan(np.pi / 4 + np.radians(a) / 2))
        return (
            EARTH * np.radians(np.asarray(lon) - self.lon) * self.stretch,
            (north(np.asarray(lat)) - north(self.lat)) * self.stretch,
        )

    def _pixel(self, x, y):
        cx = EARTH * math.radians(self.lon)
        cy = EARTH * math.log(math.tan(math.pi / 4 + math.radians(self.lat) / 2))
        half = math.pi * EARTH
        return (cx + x / self.stretch + half) * self.scale, (half - cy - y / self.stretch) * self.scale

    def height(self, x, y):
        px, py = self._pixel(np.asarray(x, float), np.asarray(y, float))
        px, py = px - self.origin[0] - 0.5, py - self.origin[1] - 0.5
        h = self.heights
        i = np.clip(px.astype(int), 0, h.shape[1] - 2)
        j = np.clip(py.astype(int), 0, h.shape[0] - 2)
        u, v = px - i, py - j
        return (h[j, i] * (1 - u) + h[j, i + 1] * u) * (1 - v) + (h[j + 1, i] * (1 - u) + h[j + 1, i + 1] * u) * v


def height_field(terrain, half_width, half_height, step):
    """Points, quads and the downhill direction (the length is the slope) of a grid."""
    x = np.arange(-half_width, half_width + 0.5 * step, step)
    y = np.arange(-half_height, half_height + 0.5 * step, step)
    gx, gy = np.meshgrid(x, y)
    z = terrain.height(gx, gy)
    dy, dx = np.gradient(z, step)
    downhill = np.stack([-dx, -dy, -(dx**2 + dy**2)], axis=-1).reshape(-1, 3)
    n = np.arange(z.size).reshape(z.shape)
    quads = np.stack([n[:-1, :-1], n[:-1, 1:], n[1:, 1:], n[1:, :-1]], axis=-1).reshape(-1, 4)
    return np.stack([gx, gy, z], axis=-1).reshape(-1, 3), quads, downhill


def everest():
    half = 8000.0
    terrain = Terrain(27.9881, 86.9250, half, half, zoom=12)
    points, quads, downhill = height_field(terrain, half, half, 40.0)
    slope = np.degrees(np.arctan(np.linalg.norm(downhill[:, :2], axis=1)))
    print(f"  {points[:, 2].min():.0f} .. {points[:, 2].max():.0f} m above the sea")
    return mesh_io.Mesh(points, [("quad", quads)], point_data={"height": points[:, 2].copy(), "slope": slope, "downhill": downhill})


# --- buildings -------------------------------------------------------------------------------------


def triangulate(p):
    """Ear clipping: triangles of a simple polygon (n x 2, counterclockwise)."""
    index = list(range(len(p)))
    cross = lambda a, b, c: (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    out, start = [], 0
    while len(index) > 3:
        for step in range(len(index)):  # going around, not always from the same corner: no fans of slivers
            k = (start + step) % len(index)
            i, j, l = index[k - 1], index[k], index[(k + 1) % len(index)]
            a, b, c = p[i], p[j], p[l]
            if cross(a, b, c) <= 0:
                continue
            inside = (m for m in index if m not in (i, j, l) and p[m] not in (a, b, c))
            if any(cross(a, b, p[m]) >= 0 and cross(b, c, p[m]) >= 0 and cross(c, a, p[m]) >= 0 for m in inside):
                continue
            out.append((i, j, l))
            del index[k]
            start = k + 1
            break
        else:  # a polygon that crosses itself
            return out
    out.append(tuple(index))
    return out


def area(p):
    return 0.5 * np.sum(p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1])


def cut_open(outer, holes):
    """One polygon without holes: each courtyard joined to the outline by a cut."""
    for hole in holes:
        far = np.linalg.norm(outer[:, None] - hole[None], axis=2)
        i, j = np.unravel_index(np.argmin(far), far.shape)
        outer = np.concatenate([outer[: i + 1], np.roll(hole, -j, axis=0), hole[j : j + 1], outer[i:]])
    return outer


def outlines(element):
    """(outline, courtyards) of a building in latitude / longitude."""
    ring = lambda geometry: np.array([(g["lat"], g["lon"]) for g in geometry])
    closed = lambda r: len(r) > 3 and np.array_equal(r[0], r[-1])
    if element["type"] == "way":
        r = ring(element["geometry"])
        return [(r[:-1], [])] if closed(r) else []
    members = {"outer": [], "inner": []}
    for m in element["members"]:
        if m["type"] == "way" and m["role"] in members:
            r = ring(m["geometry"])
            others = members[m["role"]]
            # an outline may come in pieces
            while not closed(r):
                piece = next((k for k, o in enumerate(others) if not closed(o) and any(np.array_equal(a, b) for a in (r[0], r[-1]) for b in (o[0], o[-1]))), None)
                if piece is None:
                    break
                o = others.pop(piece)
                r = r if np.array_equal(r[-1], o[0]) or np.array_equal(r[-1], o[-1]) else r[::-1]
                r = np.concatenate([r, (o if np.array_equal(r[-1], o[0]) else o[::-1])[1:]])
            others.append(r)
    outer = [r[:-1] for r in members["outer"] if closed(r)]
    inner = [r[:-1] for r in members["inner"] if closed(r)]
    return [(o, inner if len(outer) == 1 else []) for o in outer]


def building_height(tags):
    def number(text):
        try:
            return float(text.replace("m", "").replace(",", ".").strip())
        except (AttributeError, ValueError):
            return None

    levels = number(tags.get("building:levels"))
    height = number(tags.get("height")) or (3.3 * levels + 2.0 if levels else None)
    if height is None:
        height = {"garage": 3.0, "garages": 3.0, "shed": 3.0, "roof": 5.0, "church": 22.0, "house": 9.0}.get(tags["building"], 14.0)
    return min(max(height, 2.5), 250.0)


def stuttgart():
    south, west, north, east = 48.7738, 9.1700, 48.7822, 9.1890
    terrain = Terrain(0.5 * (south + north), 0.5 * (west + east), 800.0, 800.0, zoom=14)
    half_width, half_height = (float(v) for v in terrain.local(north, east))
    points, quads, downhill = height_field(terrain, half_width, half_height, 10.0)
    query = f'[out:json][timeout:60];(way["building"]({south},{west},{north},{east});relation["building"]({south},{west},{north},{east}););out geom;'
    data = download("https://overpass-api.de/api/interpreter", urllib.parse.urlencode({"data": query}).encode())

    all_points, triangles, height = [points], [], [np.zeros(len(points))]
    first, count = len(points), 0
    for element in json.loads(data)["elements"]:
        for outline in outlines(element):
            rings = [np.stack(terrain.local(r[:, 0], r[:, 1]), axis=1) for r in (outline[0], *outline[1])]
            if np.any(np.abs(rings[0]) > [half_width, half_height]) or abs(area(rings[0])) < 20.0:
                continue
            # outside counterclockwise, courtyards clockwise
            rings = [r if (area(r) > 0) == (k == 0) else r[::-1] for k, r in enumerate(rings)]
            h = building_height(element["tags"])
            ground = min(terrain.height(r[:, 0], r[:, 1]).min() for r in rings)
            for p in rings:
                i, n = np.arange(len(p)), len(p)
                j = np.roll(i, -1)
                all_points.append(np.concatenate([np.c_[p, np.full(n, ground - 1.0)], np.c_[p, np.full(n, ground + h)]]))
                triangles += [first + np.stack([i, j, j + n], axis=1), first + np.stack([i, j + n, i + n], axis=1)]
                first += 2 * n
            # the roof has its own points: sharp edges
            roof = cut_open(rings[0], rings[1:])
            all_points.append(np.c_[roof, np.full(len(roof), ground + h)])
            triangles.append(first + np.array(triangulate(roof.tolist()), dtype=np.int64).reshape(-1, 3))
            first += len(roof)
            height.append(np.full(sum(2 * len(r) for r in rings) + len(roof), h))
            count += 1
    points = np.concatenate(all_points)
    print(f"  {count} buildings, {points[:, 2].min():.0f} .. {points[:, 2].max():.0f} m above the sea")
    downhill = np.concatenate([downhill, np.zeros((len(points) - len(downhill), 3))])
    return mesh_io.Mesh(
        points,
        [("quad", quads), ("triangle", np.concatenate(triangles))],
        point_data={"height": np.concatenate(height), "above_sea": points[:, 2].copy(), "downhill": downhill},
    )


# --- a field ---------------------------------------------------------------------------------------


def arrows(at, vectors, thickness=0.05, sides=8):
    """Points and triangles of arrows; the points of one arrow follow each other."""
    a = 2 * np.pi * np.arange(sides) / sides
    circle = lambda radius, x: np.c_[np.full(sides, x), radius * np.cos(a), radius * np.sin(a)]
    # along x, length 1: shaft, base and tip of the head
    shape = np.concatenate([circle(thickness, 0.0), circle(thickness, 0.65), circle(2.4 * thickness, 0.65), [[1.0, 0.0, 0.0], [0.0, 0.0, 0.0]]])
    i, j, n = np.arange(sides), np.roll(np.arange(sides), -1), sides
    tip, end = np.full(n, 3 * n), np.full(n, 3 * n + 1)
    faces = np.concatenate([np.c_[i, i + n, j + n], np.c_[i, j + n, j], np.c_[i + n, i + 2 * n, j + 2 * n], np.c_[i + n, j + 2 * n, j + n],
                            np.c_[i + 2 * n, tip, j + 2 * n], np.c_[j, end, i]])
    length = np.linalg.norm(vectors, axis=1)
    x = vectors / length[:, None]
    y = np.cross(np.where(np.abs(x[:, 2:]) < 0.9, [[0.0, 0.0, 1.0]], [[1.0, 0.0, 0.0]]), x)
    y /= np.linalg.norm(y, axis=1)[:, None]
    frames = np.stack([x, y, np.cross(x, y)], axis=1) * length[:, None, None]
    points = at[:, None] + np.einsum("pk,akx->apx", shape, frames)
    return points.reshape(-1, 3), (faces[None, :, ::-1] + len(shape) * np.arange(len(at))[:, None, None]).reshape(-1, 3), len(shape)


def induction():
    import mesh_bem
    import mesh_proc
    from mesh_bem.drivers import eddy3d_hpsi

    g = mesh_proc.generate
    ring = g.torus(0.08, 0.01, 72, 18, inside=1)
    ball = g.icosphere(0.025, 3, [0.0, 0.0, 0.03], inside=2)
    scene = mesh_bem.EddyScene(
        frequency=200.0,
        conductors=[dict(domain=1, sigma=5.8e7), dict(domain=2, sigma=5.8e7)],
        coils=[(0, 0, -0.03, 0, 0, 1, 0.06, 1000.0)],
    )
    solution = eddy3d_hpsi.run(mesh_proc.merge(ring, ball), scene)
    metal = solution.to_mesh()
    triangles = np.asarray(metal.cells_dict["triangle"])
    current = np.zeros((len(metal.points), 3), dtype=complex)  # per triangle -> per point
    for corner in triangles.T:
        np.add.at(current, corner, np.asarray(metal.cell_data["J_surface_density"][0]))
    current /= np.maximum(np.bincount(triangles.ravel(), minlength=len(current)), 1)[:, None]

    # The walls behind and the floor
    def sheet(origin, u, v, nu, nv):
        a, b = np.meshgrid(np.linspace(0, 1, nu), np.linspace(0, 1, nv))
        p = np.asarray(origin) + a.reshape(-1, 1) * np.asarray(u) + b.reshape(-1, 1) * np.asarray(v)
        n = np.arange(nu * nv).reshape(nv, nu)
        return p, np.stack([n[:-1, :-1], n[:-1, 1:], n[1:, 1:], n[1:, :-1]], axis=-1).reshape(-1, 4)

    sheets = [
        sheet((0.15, -0.15, -0.06), (-0.30, 0, 0), (0, 0, 0.2), 91, 61),
        sheet((-0.15, -0.15, -0.06), (0, 0.30, 0), (0, 0, 0.2), 91, 61),
        sheet((-0.15, -0.15, -0.06), (0.30, 0, 0), (0, 0.30, 0), 91, 91),
    ]
    size = np.linalg.norm(np.abs(current), axis=1)
    points, faces, quads, strength = [np.asarray(metal.points)], [triangles], [], [size / size.max()]
    first = len(points[0])

    def add_arrows(at, vectors, values):
        nonlocal first
        p, t, per_arrow = arrows(at, vectors)
        points.append(p)
        faces.append(t + first)
        strength.append(np.repeat(values, per_arrow))
        first += len(p)

    # The field on the walls and the floor
    fields = [np.asarray(solution.fields(p)["B"]) for p, _ in sheets]
    top = max(np.percentile(np.linalg.norm(np.abs(b), axis=1), 99.5) for b in fields)
    for (p, q), b in zip(sheets, fields):
        points.append(p)
        quads.append(q + first)
        strength.append(np.minimum(np.linalg.norm(np.abs(b), axis=1) / top, 1.0))
        first += len(p)
    # ... and in the space between, except inside of the metal
    axes = [np.linspace(lo, hi, n) for lo, hi, n in ((-0.13, 0.13, 12), (-0.13, 0.13, 12), (-0.045, 0.12, 8))]
    lattice = np.stack(np.meshgrid(*axes), axis=-1).reshape(-1, 3)
    field = solution.fields(lattice)
    outside = np.asarray(field["domain"]) == 0
    lattice, b = lattice[outside], np.real(np.asarray(field["B"])[outside]) / top
    size = np.maximum(np.linalg.norm(b, axis=1), 1e-9)
    length = 0.022 * np.clip(size, 0.03, 1.0) ** 0.4  # (weak ones stay visible)
    add_arrows(lattice, b / size[:, None] * length[:, None], np.minimum(size, 1.0))
    # Currents on the metal, a quarter period after the coil's, where they are strongest
    j = np.imag(current)
    size = np.linalg.norm(j, axis=1)
    chosen = np.arange(0, len(j), 7)
    chosen = chosen[size[chosen] > 0.15 * size.max()]
    add_arrows(points[0][chosen], 0.016 * j[chosen] / size.max(), size[chosen] / size.max())
    return mesh_io.Mesh(
        np.concatenate(points),
        [("triangle", np.concatenate(faces)), ("quad", np.concatenate(quads))],
        point_data={"strength": np.concatenate(strength)},
    )


SCENES = {"everest": everest, "stuttgart": stuttgart, "induction": induction}

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("scenes", nargs="*", metavar="scene", help=", ".join(SCENES) + " (default: all)")
    parser.add_argument("-o", "--output", default=os.path.join("tmp", "scenes"))
    args = parser.parse_args()
    unknown = [name for name in args.scenes if name not in SCENES]
    if unknown:
        parser.error(f"no scene {unknown[0]!r}: " + ", ".join(SCENES))
    os.makedirs(args.output, exist_ok=True)
    for name in args.scenes or SCENES:
        print(name)
        mesh = SCENES[name]()
        path = os.path.join(args.output, name + ".vtu")
        mesh_io.write(path, mesh, binary=True, compression="zlib")
        cells = sum(len(block) for block in mesh.cells)
        print(f"  {path}: {len(mesh.points)} points, {cells} cells, {os.path.getsize(path) / 1e6:.1f} MB")
