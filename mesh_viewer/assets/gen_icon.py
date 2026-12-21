#!/usr/bin/env python3
"""Generates the mesh_viewer icon: a projected torus mesh with flow arrows, a selected patch and
one triangle pulled out of it.

    python3 mesh_viewer/assets/gen_icon.py      # needs rsvg-convert (librsvg)

mesh_viewer.svg   the icon (Linux application menu)
mesh_viewer.ico   the icon in mesh_viewer.exe; 16 - 32 px use a coarser drawing without arrows

Both are committed, so building needs neither tool.
"""
import math
import struct
import subprocess
from pathlib import Path

HERE = Path(__file__).resolve().parent
CX, CY = 128.0, 129.0
R, r = 69.5, 33.0  # torus radii in icon units (256 x 256), orthographic
ELEV = math.radians(52)  # camera elevation above the torus plane
LIGHT = (-0.25, 0.30, 0.92)  # camera space: x right, y up, z to the viewer
ORANGE, ARROW = "#FF9A2E", "#2BF07A"
STOPS = [(-1.0, (32, 58, 178)), (-0.72, (36, 112, 205)), (-0.42, (30, 186, 208)), (-0.14, (76, 205, 140)),
         (0.10, (212, 206, 66)), (0.36, (246, 150, 40)), (0.62, (232, 84, 38)), (1.0, (190, 28, 40))]


def torus(u, v, lift=0.0):
    """Camera space: u around the ring (0 right, 90 deg back), v around the tube (90 deg top)."""
    q = r + lift
    x, y, z = (R + q * math.cos(v)) * math.cos(u), (R + q * math.cos(v)) * math.sin(u), q * math.sin(v)
    s, c = math.sin(ELEV), math.cos(ELEV)
    return (x, y * s + z * c, z * s - y * c)


def screen(p):
    return (CX + p[0], CY - p[1])


def normal(a, b, c):
    d, e = [b[k] - a[k] for k in range(3)], [c[k] - a[k] for k in range(3)]
    n = (d[1] * e[2] - d[2] * e[1], d[2] * e[0] - d[0] * e[2], d[0] * e[1] - d[1] * e[0])
    length = math.sqrt(sum(k * k for k in n))
    return tuple(k / length for k in n)


def color(x, n):
    t = max(-1.0, min(1.0, x / (R + r)))
    for (t0, c0), (t1, c1) in zip(STOPS, STOPS[1:]):
        if t <= t1:
            k = (t - t0) / (t1 - t0)
            rgb = [a + k * (b - a) for a, b in zip(c0, c1)]
            break
    light = 0.42 + 0.62 * max(0.0, sum(a * b for a, b in zip(n, LIGHT)))
    return "#" + "".join(f"{min(255, int(c * light)):02x}" for c in rgb)


def path(points, close=True):
    return "M" + "L".join(f"{x:.1f} {y:.1f}" for x, y in points) + ("Z" if close else "")


def draw(small=False):
    nu, nv = (12, 8) if small else (16, 12)
    edge = 2.6 if small else 1.0
    du, dv = 2 * math.pi / nu, 2 * math.pi / nv
    # the selected quads (i around the ring, j around the tube) and the one that lost a triangle
    selected = {(1, 1), (1, 2), (0, 2)} if small else {(1, 2), (1, 3), (1, 4), (2, 2), (2, 3), (2, 4), (2, 5)}
    hole = (1, 1) if small else (1, 3)

    faces, diagonals, patch, patch_edges = [], [], [], {}
    pulled = None
    for i in range(nu):
        for j in range(nv):
            p = [torus((i + a) * du, (j + b) * dv) for a, b in ((0, 0), (1, 0), (1, 1), (0, 1))]
            n = normal(p[0], p[1], p[3])
            if n[2] <= 0:
                continue
            q = [screen(k) for k in p]
            depth = sum(k[2] for k in p)
            faces.append((depth, path(q), color(sum(k[0] for k in p) / 4, n)))
            diagonals.append((depth, path([q[0], q[2]], close=False)))
            if (i, j) in selected:
                patch.append(path(q))
                for a, b in ((0, 1), (1, 2), (2, 3), (3, 0)):  # an edge used once is on the outline
                    key = frozenset((tuple(round(k, 3) for k in q[a]), tuple(round(k, 3) for k in q[b])))
                    patch_edges[key] = patch_edges.get(key, 0) + 1
            if (i, j) == hole:
                pulled = [q[0], q[1], q[2]]
    faces.sort()

    out = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 256 256" width="256" height="256">',
           '<rect x="1" y="1" width="254" height="254" fill="#080808" stroke="#484848" stroke-width="2"/>',
           f'<g stroke="#0A1520" stroke-width="{edge}" stroke-linejoin="round">']
    out += [f'<path d="{d}" fill="{fill}"/>' for _, d, fill in faces]
    out.append("</g>")
    if not small:
        out.append(f'<path d="{"".join(d for _, d in diagonals)}" fill="none" stroke="#0A1520" '
                   'stroke-opacity="0.4" stroke-width="0.6"/>')

        # flow arrows from the blue side to the red one: (u start, v, length), degrees; around the
        # front counterclockwise, around the back clockwise (negative lengths)
        arrows = []
        for v, step, length in ((15, 27, 15), (45, 30, 18), (75, 31, 19), (105, 35, 21), (135, 42, 24)):
            arrows += [(u, v, length) for u in range(166, 372 - length, step)]
            arrows += [(u, v, -length) for u in range(150, 72 + length, -step)]
        lines, heads = [], []
        for u0, v, length in arrows:
            uv = [(math.radians(u0 + length * k / 6), math.radians(v)) for k in range(7)]
            facing = [torus(a, b, 1.0)[2] - torus(a, b)[2] for a, b in uv]
            if min(facing) < 0.3:
                continue  # turned away from the viewer
            pts = [screen(torus(a, b, 0.5)) for a, b in uv]
            (x0, y0), (x1, y1) = pts[-2], pts[-1]
            size = math.hypot(x1 - x0, y1 - y0)
            dx, dy = (x1 - x0) / size, (y1 - y0) / size
            lines.append(path(pts, close=False))
            heads.append(path([(x1 + 4.5 * dx, y1 + 4.5 * dy), (x1 - 1.5 * dx - 3 * dy, y1 - 1.5 * dy + 3 * dx),
                               (x1 - 1.5 * dx + 3 * dy, y1 - 1.5 * dy - 3 * dx)]))
        out.append(f'<path d="{"".join(lines)}" fill="none" stroke="{ARROW}" stroke-width="1.5" '
                   'stroke-linecap="round"/>')
        out.append(f'<path d="{"".join(heads)}" fill="{ARROW}"/>')

    # the selection: tinted cells, thin inner edges, a bright outline with a glow
    outline = "".join(path(list(key), close=False) for key, count in patch_edges.items() if count == 1)
    out.append(f'<path d="{"".join(patch)}" fill="#D98A20" fill-opacity="0.75" stroke="#FFC46B" '
               f'stroke-width="{edge}" stroke-linejoin="round"/>')
    out.append(f'<path d="{path(pulled)}" fill="#1C0F08" stroke="{ORANGE}" stroke-width="{edge}" '
               'stroke-linejoin="round"/>')
    for width, opacity in ((5, 0.25), (2, 1)) if not small else ((5, 1),):
        out.append(f'<path d="{outline}" fill="none" stroke="{ORANGE}" stroke-opacity="{opacity}" '
                   f'stroke-width="{width}" stroke-linecap="round"/>')

    # the pulled-out triangle
    mx, my = sum(x for x, _ in pulled) / 3, sum(y for _, y in pulled) / 3
    grow, dx, dy = (1.5, 28, -32) if small else (1.15, 34, -42)
    moved = [(mx + grow * (x - mx) + dx, my + grow * (y - my) + dy) for x, y in pulled]
    if not small:
        out.append(f'<path d="{"".join(path([a, b], close=False) for a, b in zip(pulled, moved))}" fill="none" '
                   f'stroke="{ORANGE}" stroke-width="1.2" stroke-dasharray="3 2.5"/>')
    out.append(f'<path d="{path(moved)}" fill="#C47A22" stroke="{ORANGE}" stroke-width="{5 if small else 2}" '
               'stroke-linejoin="round"/>')
    out.append("</svg>")
    return "\n".join(out) + "\n"


def png(svg, size):
    return subprocess.run(["rsvg-convert", "-w", str(size), "-h", str(size)], input=svg.encode(),
                          stdout=subprocess.PIPE, check=True).stdout


def ico(images):
    """A directory of PNG images (Windows Vista and later)."""
    out, offset = struct.pack("<HHH", 0, 1, len(images)), 6 + 16 * len(images)
    for size, data in images:
        out += struct.pack("<BBBBHHII", size % 256, size % 256, 0, 0, 1, 32, len(data), offset)  # 0: 256
        offset += len(data)
    return out + b"".join(data for _, data in images)


if __name__ == "__main__":
    full, small = draw(), draw(small=True)
    (HERE / "mesh_viewer.svg").write_text(full, encoding="utf-8")
    (HERE / "mesh_viewer.ico").write_bytes(
        ico([(s, png(small if s <= 32 else full, s)) for s in (16, 24, 32, 48, 64, 128, 256)]))
    print(f"wrote {HERE}/mesh_viewer.svg, mesh_viewer.ico")
