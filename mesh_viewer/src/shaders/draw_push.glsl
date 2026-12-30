#include "to_picture.glsl"

// Push constants of all mesh pipelines (surfaces, edges, nodes, highlight, outline).
// Must match DrawPushConstants in render/vertex_formats.hpp. The meaning of some
// fields depends on the pipeline:
layout(push_constant) uniform Push
{
    vec4 to_picture[4]; // see placed()
    vec4 light_dir; // xyz: direction towards the light (model space; smooth lines: background color), w: surface opacity
                    // edges in a headset: xyz: the point between the eyes (model space), w: pixels at depth 1, squared
                    //     (0: a flat picture); smooth lines: w: where they begin to fade out
    vec4 color;     // uniform color (edges / nodes / solid surface / highlight)
    vec4 params;    // x: shrink factor (outline: width px), y: point size (edges: fade-out length px),
                    // z: surfaces: lighting (+1), back-face tint (+2), one value per face (+4), light in the
                    //    room (+8),
                    // edges: line width px, w: surface color map row
                    // (-1 block colors, -2 solid)
                    // smooth lines: x, y, w: the point around which they fade out
    vec4 depth;     // x: depth offset (placed()) = projection(2,3), y: pull towards the camera (fraction of distance;
                    //    surfaces: pixel size at eye depth 1; smooth lines: where they are gone, 0: they do not
                    //    fade),
                    // zw: surfaces: scalar min, 1 / (max - min); nodes: px diameter per model unit of element size at depth 1,
                    //     fade size px; edges: half the viewport size px
} pc;

// A position of the model in clip space.
vec4 placed(vec3 position)
{
    return to_picture(pc.to_picture, pc.depth.x, position);
}
