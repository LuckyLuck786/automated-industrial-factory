#version 330 core
// Light shaft volume (feature 11): the unit cube mapped onto a sheared box, the
// skylight strip extruded along the sun direction down to the floor.
layout(location = 0) in vec3 a_position; // unit cube [0, 1]^3
uniform mat4 u_box;                       // columns: strip length, strip width, extrusion, origin
uniform mat4 u_view_projection;
out vec3 v_world;

void main()
{
    vec4 world = u_box * vec4(a_position, 1.0);
    v_world = world.xyz;
    gl_Position = u_view_projection * world;
}
