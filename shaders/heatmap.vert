#version 330 core
// Floor traffic heat map (feature 7): one quad over the heat-map grid, just
// above the floor, generated from gl_VertexID (no vertex buffer).
uniform mat4 u_view_projection;
uniform vec4 u_rect;    // min x, min z, max x, max z (world, OpenGL axes)
uniform float u_height; // overlay height above y = 0
out vec2 v_uv;
void main()
{
    const vec2 corners[4] = vec2[4](vec2(0, 0), vec2(1, 0), vec2(0, 1), vec2(1, 1));
    vec2 c = corners[gl_VertexID];
    v_uv = c;
    vec3 p = vec3(mix(u_rect.x, u_rect.z, c.x), u_height, mix(u_rect.y, u_rect.w, c.y));
    gl_Position = u_view_projection * vec4(p, 1.0);
}
