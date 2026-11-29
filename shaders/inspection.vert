#version 330 core
// Inspection scan beam: a light sheet from the scan bar down to the belt.
layout(location = 0) in vec3 a_position;
layout(location = 1) in vec2 a_uv;
uniform mat4 u_view_projection;
out vec2 v_uv;
void main()
{
    v_uv = a_uv;
    gl_Position = u_view_projection * vec4(a_position, 1.0);
}
