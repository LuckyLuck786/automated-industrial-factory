#version 330 core
// Shadow pass: render depth as seen from the key light.
layout(location = 0) in vec3 a_position;
uniform mat4 u_model[INSTANCE_BATCH]; // feature 14: one matrix per instance
uniform mat4 u_light_view_projection;
void main()
{
    gl_Position = u_light_view_projection * u_model[gl_InstanceID] * vec4(a_position, 1.0);
}
