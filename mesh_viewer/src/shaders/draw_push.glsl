// Push constants of all mesh pipelines (surfaces, edges, nodes, highlight, outline).
// Must match DrawPushConstants in render/vertex_formats.hpp. The meaning of some
// fields depends on the pipeline:
layout(push_constant) uniform Push
{
    mat4 mvp;
    vec4 light_dir; // xyz: direction towards the light (model space; smooth lines: background color), w: surface opacity
    vec4 color;     // uniform color (edges / nodes / solid surface / highlight)
    vec4 params;    // x: shrink factor (outline: width px), y: point size (edges: fade-out length px),
                    // z: surfaces: lighting (+1) and back-face tint (+2), edges: line width px, w: surface color map row
                    // (-1 block colors, -2 solid)
    vec4 depth;     // x: projection(2,3), y: pull towards the camera (fraction of distance;
                    //    surfaces: pixel size at eye depth 1),
                    // zw: surfaces: scalar min, 1 / (max - min); nodes: px diameter per model unit of element size at depth 1,
                    //     fade size px; edges: half the viewport size px
} pc;
