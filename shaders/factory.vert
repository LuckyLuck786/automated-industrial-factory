#version 330 core
// Main lit pass: transforms each vertex by the model, view and projection
// matrices and passes world-space data to the fragment shader.
layout(location = 0) in vec3 a_position;
layout(location = 1) in vec3 a_normal;
layout(location = 2) in vec2 a_uv;
layout(location = 3) in vec4 a_tangent; // feature 10: xyz tangent, w handedness

// feature 14: instanced drawing. One draw call renders up to INSTANCE_BATCH copies
// of a primitive (the renderer defines INSTANCE_BATCH, RENDER_INSTANCE_BATCH in
// draw_list.h); copy gl_InstanceID reads its own model and normal matrix.
uniform mat4 u_model[INSTANCE_BATCH];
uniform mat3 u_normal_matrix[INSTANCE_BATCH]; // inverse-transpose of u_model
uniform mat4 u_view;
uniform mat4 u_projection;
uniform mat4 u_light_view_projection;  // for shadow-map lookups
uniform vec2 u_uv_offset;              // conveyor belt scrolling

out vec3 v_world;
out vec3 v_normal;
out vec2 v_uv;
out vec4 v_light_clip;
out vec4 v_tangent; // feature 10
// feature 11: cascade 0 shadow-map position and view depth for the cascade choice
uniform mat4 u_csm_view_projection;
out vec4 v_csm_clip;
out float v_view_depth;

void main()
{
    mat4 model = u_model[gl_InstanceID];
    vec4 world = model * vec4(a_position, 1.0);
    v_world = world.xyz;
    v_normal = u_normal_matrix[gl_InstanceID] * a_normal;
    v_uv = a_uv + u_uv_offset;
    // feature 10: tangents are surface directions (3x3 model matrix); a mirroring
    // matrix flips the handedness of the frame.
    mat3 m3 = mat3(model);
    v_tangent = vec4(m3 * a_tangent.xyz, a_tangent.w * (determinant(m3) < 0.0 ? -1.0 : 1.0));
    v_light_clip = u_light_view_projection * world;
    v_csm_clip = u_csm_view_projection * world; // feature 11
    v_view_depth = -(u_view * world).z;
    gl_Position = u_projection * u_view * world;
}
