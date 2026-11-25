// Placing a node sprite (node.vert, cell_node.vert); needs draw_push.glsl.
//
// The node is pulled towards the camera by a small fraction of its distance so it
// wins against the edges ending in it. Scaling the eye-space position by s keeps
// the screen position and maps to clip space as
//   clip' = s * clip + (1 - s) * (0, 0, P[3][2], 0),
// so this works at any zoom level / depth range. World-sized nodes shrink with
// the distance like the elements, up to the maximum size, and fade out when small.
// Sets gl_Position / gl_PointSize and returns the opacity.
float place_node(vec4 clip)
{
    float s = 1.0 - pc.depth.y;
    gl_Position = s * clip + vec4(0.0, 0.0, (1.0 - s) * pc.depth.x, 0.0);

    float size = pc.depth.z > 0.0 ? min(pc.depth.z / max(clip.w, 1e-6), pc.params.y) : pc.params.y;
    float fade = pc.depth.w;
    float alpha = fade > 0.0 ? smoothstep(0.5 * fade, fade, size) : 1.0;
    if (alpha <= 0.0)
        gl_Position = vec4(0.0, 0.0, 2.0, 1.0); // too small: clipped away
    gl_PointSize = max(size, 1.0);
    return alpha;
}
