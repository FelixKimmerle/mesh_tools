#pragma once

// How long the pictures for a headset take, without one (fake_headset.hpp): scenes of several sizes, as large as a
// Quest 2 wants them, drawn as fast as this computer can.
//
//     mesh_viewer_test --vr-benchmark [--size <w>x<h>] [--msaa <n>] [--frames <n>] [--close] [--hz <n>] [--auto]
//                      [--inside] [--opacity <0..1>] [--only <part of a look's name>] [mesh files]
//
// `argv`: what follows --vr-benchmark. Without files: spheres of up to 1.3 million triangles. --hz: at the pace of a
// headset instead. GPUs that save power are then much slower than at full load (the times say how much).
// --close: the scene fills the view. --inside: the viewer is in it ("Go inside") and looks around.
// --auto: a lower resolution where the GPU is too slow for that pace (or for 90 Hz), as in the application.
// Looks: "surface + edges", "surface", "exploded", "playing" (30 time steps per second). "1 of 20": so many pictures
// take this long or longer.
int run_headset_benchmark(int argc, char** argv);
