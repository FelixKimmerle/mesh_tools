// Fading out edges that are short on screen (edge.vert, cell_edge.vert): zoomed out,
// a dense mesh would otherwise be covered by lines. Both ends of an edge compute the
// same length, so a fully faded edge is clipped away as a whole (no rasterization).

// Opacity of the edge from clip-space `a` (this end) to `b`: 1 at `min_px` pixels and
// longer, 0 at half of it and shorter. `half_viewport`: half the viewport size in px.
float edge_alpha(vec4 a, vec4 b, float min_px, vec2 half_viewport)
{
    if (min_px <= 0.0 || a.w <= 1e-6 || b.w <= 1e-6)
        return 1.0; // off, or crossing the camera plane (long on screen anyway)
    vec2 d = (a.xy / a.w - b.xy / b.w) * half_viewport;
    return smoothstep(0.5 * min_px, min_px, length(d));
}

// The position to output for an edge end: clipped away when invisible.
vec4 faded_position(vec4 clip, float alpha)
{
    return alpha > 0.0 ? clip : vec4(0.0, 0.0, 2.0, 1.0);
}
