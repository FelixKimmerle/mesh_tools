// Fading out dense edges (edge.vert, cell_edge.vert): zoomed out, a fine mesh would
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

// Opacity of the edge from clip-space `a` (this end) to `b` of the cell with clip-space center
// `c`. `min_px`: elements smaller than this on screen (edge length of an equilateral triangle
// of the same area) fade out, gone at half of it (0: no fading at all),
// `width_px`: the line width, `half_viewport`: half the viewport size in px.
float edge_alpha(vec4 a, vec4 b, vec4 c, float min_px, float width_px, vec2 half_viewport)
{
    if (min_px <= 0.0 || a.w <= 1e-6 || b.w <= 1e-6 || c.w <= 1e-6)
        return 1.0; // off, or crossing the camera plane (long on screen anyway)
    vec2 pa = a.xy / a.w * half_viewport;
    vec2 pb = b.xy / b.w * half_viewport;
    vec2 pc = c.xy / c.w * half_viewport;
    vec2 ab = pb - pa;
    vec2 ac = pc - pa;
    // Twice the screen area of the triangle (a, b, center): a third of the triangle's area for
    // each of its edges (a quarter of a quad's), so all edges of a cell get the same value and
    // fade together (the distance to each edge alone would fade the edges squeezed by a grazing
    // view first and turn triangles into quads). Symmetric in a / b: both ends agree.
    float area2 = abs(ab.x * ac.y - ab.y * ac.x);
    float d = sqrt(area2 / 3.4641);  // center to edge distance of the equilateral triangle
    float size = 3.4641 * d;         // its edge length (2 sqrt(3) d)
    float density = min(1.0, edge_max_coverage * d / max(width_px, 1.0));
    return density * smoothstep(0.5 * min_px, min_px, size);
}

// The position to output for an edge end: clipped away when invisible.
vec4 faded_position(vec4 clip, float alpha)
{
    return alpha > 0.0 ? clip : vec4(0.0, 0.0, 2.0, 1.0);
}
