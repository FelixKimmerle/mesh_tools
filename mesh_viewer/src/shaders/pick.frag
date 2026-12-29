#version 450

layout(location = 0) flat in uint v_face;

layout(push_constant) uniform Push
{
    vec4 place[4];
    float depth_offset;
    float shrink;
    uint object;
} pc;

layout(location = 0) out uvec2 out_id; // x: object slot + 1 (0 = nothing), y: face

void main()
{
    out_id = uvec2(pc.object, v_face);
}
