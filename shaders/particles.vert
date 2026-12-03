#version 330 core
// Welding sparks (feature 04): velocity-aligned streak quads built on the CPU.
layout(location = 0) in vec3 a_position;
layout(location = 1) in vec4 a_color;   // linear HDR colour, alpha = fade
layout(location = 2) in float a_side;   // -1 .. 1 across the streak
uniform mat4 u_view_projection;
out vec4 v_color;
out float v_side;
void main()
{
    v_color = a_color;
    v_side = a_side;
    gl_Position = u_view_projection * vec4(a_position, 1.0);
}
