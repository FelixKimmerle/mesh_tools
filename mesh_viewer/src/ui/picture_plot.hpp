#pragma once

namespace mesh_tools::viewer::headset
{
class PictureTimes;
}

namespace mesh_tools::viewer
{

// The pictures of the last seconds: how long the processor and the graphics card worked for each of them, one above
// the other, and for the window on the monitor on top of that, against the time there was. Red: it came too late. As
// wide as there is room, `height` in pixels, with a legend below.
void picture_plot(const headset::PictureTimes& times, float height);

} // namespace mesh_tools::viewer
