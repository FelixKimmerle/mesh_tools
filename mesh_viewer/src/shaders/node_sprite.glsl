// Placing a node sprite (node.vert, cell_node.vert); needs draw_push.glsl.
//
// The node is pulled towards the camera by a small fraction of its distance so it
// wins against the edges ending in it. Scaling the eye-space position by s keeps
// the screen position and maps to clip space as
//   clip' = s * clip + (1 - s) * (0, 0, P[3][2], 0),
// so this works at any zoom level / depth range. World-sized nodes shrink with
// the distance like the elements, up to the maximum size, and fade out when small.
//
// The world size follows the node's own element: its distance to the owning cell's center
// (`cell_center`), about 1 / 1.5 of an edge for triangles, tets and quads (hexes: 1 / 1.15),
// so graded meshes get nodes in proportion to their elements everywhere (the mean edge length
// of the whole mesh fits neither the fine nor the coarse parts). A node at its cell's center
// (point clouds, vertex cells) has no element: fixed size.
// Sets gl_Position / gl_PointSize and returns the opacity.
float place_node(vec4 clip, vec3 position, vec3 cell_center)
{
    float s = 1.0 - pc.depth.y;
    gl_Position = s * clip + vec4(0.0, 0.0, (1.0 - s) * pc.depth.x, 0.0);

    float element = 1.5 * length(position - cell_center); // ~ the local edge length (model space)
    float size = pc.depth.z > 0.0 && element > 0.0 ? min(pc.depth.z * element / max(clip.w, 1e-6), pc.params.y)
                                                   : pc.params.y;
    float fade = pc.depth.w;
    // A wide ramp: sizes vary from node to node (one owning cell each), so a narrow one would
    // switch neighbours on and off (sparkle) instead of dimming them together.
    float alpha = fade > 0.0 ? smoothstep(0.5 * fade, 2.0 * fade, size) : 1.0;
    if (alpha <= 0.0)
        gl_Position = vec4(0.0, 0.0, 2.0, 1.0); // too small: clipped away
    gl_PointSize = max(size, 1.0);
    return alpha;
}
