#version 330 core
// SSAO prepass: view-space normal and linear depth. Same uniform names as
// factory.vert, so the renderer's colour pass drives it unchanged.
layout(location = 0) in vec3 a_position;
layout(location = 1) in vec3 a_normal;
layout(location = 2) in vec2 a_uv;

uniform mat4 u_model[INSTANCE_BATCH];         // feature 14: one matrix per instance
uniform mat3 u_normal_matrix[INSTANCE_BATCH];
uniform mat4 u_view;
uniform mat4 u_projection;
uniform vec2 u_uv_offset;

out vec3 v_view_normal;
out float v_view_depth;
out vec2 v_uv;

void main()
{
    vec4 view = u_view * (u_model[gl_InstanceID] * vec4(a_position, 1.0));
    v_view_normal = mat3(u_view) * (u_normal_matrix[gl_InstanceID] * a_normal);
    v_view_depth = -view.z;
    v_uv = a_uv + u_uv_offset;
    gl_Position = u_projection * view;
}
