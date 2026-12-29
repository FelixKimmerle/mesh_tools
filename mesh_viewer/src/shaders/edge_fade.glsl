// Fading out dense edges (edge.vert, cell_edge.vert; needs draw_push.glsl): zoomed out, a fine mesh would
// otherwise be covered by lines. Both ends of an edge compute the same opacity, so a fully
// faded edge is clipped away as a whole (no rasterization).
//
// What matters is how much of the surface the lines cover: about w / d for lines of width w,
// with d the screen distance from a cell's center to its edges (the same for triangles and
// quads: 3.46 / L line length per area and d = L / 2 sqrt(3), 2 / L and d = L / 2). Drawn
// opaque, a mesh with 6 px elements is ~80 % lines: a black mass, with a hard boundary (and
// moire) wherever the element size crosses a fixed length threshold. Instead the opacity
// scales with d, like a thinner line, so the edges never darken more than about
// `edge_max_coverage` of the surface, and fade out smoothly when the elements get smaller
// than `min_px` (gone at half of it). d comes from the cell's screen area, not the edge's own
// length, so it also sees surfaces at grazing angles, where long edges are squeezed into
// dense rows.
const float edge_max_coverage = 0.3; // share of the surface the edges may darken

// Twice the screen area (px) of the triangle from an edge to the center of its cell: a third of a
// triangle's area for each of its edges (a quarter of a quad's), so all edges of a cell get the same
// value and fade together (the distance to each edge alone would fade the edges squeezed by a grazing
// view first and turn triangles into quads). Symmetric in the ends `a` and `b`: both agree.
//
// In a flat picture: from clip-space positions. Negative: crosses the camera plane.
float edge_area2(vec4 a, vec4 b, vec4 c, vec2 half_viewport)
{
    if (a.w <= 1e-6 || b.w <= 1e-6 || c.w <= 1e-6)
        return -1.0;
    vec2 pa = a.xy / a.w;
    vec2 ab = (b.xy / b.w - pa) * half_viewport;
    vec2 ac = (c.xy / c.w - pa) * half_viewport;
    return abs(ab.x * ac.y - ab.y * ac.x);
}

// In a headset: from positions in space, as large as they look from `eye`, wherever the head turns.
// `eye` lies between the two eyes, for both of their pictures: seen from the side, an element can be twice
// as large for one eye as for the other. Its edges would then show for only one of them, which flickers.
// `px`: pixels at depth 1, squared.
float edge_area2(vec3 a, vec3 b, vec3 c, vec3 eye, float px)
{
    vec3 to_eye = eye - c;
    float distance2 = max(dot(to_eye, to_eye), 1e-20);
    return abs(dot(cross(b - a, c - a), to_eye)) / (distance2 * sqrt(distance2)) * px;
}

// Opacity of an edge. `min_px`: elements smaller than this on screen (edge length of an equilateral
// triangle of the same area) fade out, gone at half of it (0: no fading at all), `width_px`: the line
// width.
float edge_alpha(float area2, float min_px, float width_px)
{
    if (min_px <= 0.0 || area2 < 0.0)
        return 1.0; // off, or long on screen anyway
    float d = sqrt(area2 / 3.4641);  // center to edge distance of the equilateral triangle
    float size = 3.4641 * d;         // its edge length (2 sqrt(3) d)
    float density = min(1.0, edge_max_coverage * d / max(width_px, 1.0));
    return density * smoothstep(0.5 * min_px, min_px, size);
}

// The end `a` of an edge (model space) in clip space, and the edge's opacity. Clipped away when invisible.
vec4 place_edge(vec3 a, vec3 b, vec3 center, out float alpha)
{
    vec4 clip = placed(a);
    float area2 = pc.light_dir.w > 0.0
                      ? edge_area2(a, b, center, pc.light_dir.xyz, pc.light_dir.w)
                      : edge_area2(clip, placed(b), placed(center), pc.depth.zw);
    alpha = edge_alpha(area2, pc.params.y, pc.params.z);
    return alpha > 0.0 ? clip : vec4(0.0, 0.0, 2.0, 1.0);
}
