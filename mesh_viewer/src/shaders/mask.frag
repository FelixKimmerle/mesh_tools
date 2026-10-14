#version 450

// Selection mask: 1 wherever a selected triangle covers the pixel.
layout(location = 0) out float out_mask;

void main()
{
    out_mask = 1.0;
}
