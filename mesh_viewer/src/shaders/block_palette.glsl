// "Block Colors": one muted color per cell block, readable on the dark background
// with black edges (surface.vert, cell_surface.vert).
const vec3 block_palette[8] = vec3[8](vec3(0.70, 0.72, 0.75), // light gray
                                      vec3(0.36, 0.62, 0.85), // blue
                                      vec3(0.90, 0.62, 0.30), // orange
                                      vec3(0.45, 0.75, 0.45), // green
                                      vec3(0.82, 0.45, 0.50), // red
                                      vec3(0.65, 0.55, 0.82), // purple
                                      vec3(0.85, 0.80, 0.45), // yellow
                                      vec3(0.45, 0.78, 0.78)  // teal
);
