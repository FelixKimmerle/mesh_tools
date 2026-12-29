// How bright a surface is. `normal`: to the side that is seen, any length. `to_light`: any length, same space.
// `in_room`: the light stays where it is (render/vertex_formats.hpp, Light). Then a surface is brighter the more it
// is turned to the light, all the way round: nothing is just dark. Else it is a headlight, for both sides alike.
float light_on(vec3 normal, vec3 to_light, bool in_room)
{
    const float facing = dot(normalize(normal), normalize(to_light));
    return in_room ? 0.5 + 0.5 * facing : abs(facing);
}
