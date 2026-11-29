#version 330 core
// SSAO prepass: attachment 0 = view normal * 0.5 + 0.5, attachment 1 = linear
// depth in metres. The ALPHA_TEST variant discards like factory.frag (fences).
in vec3 v_view_normal;
in float v_view_depth;
in vec2 v_uv;
layout(location = 0) out vec4 out_normal;
layout(location = 1) out float out_depth;

uniform vec4 u_base_color;
uniform vec4 u_tint;
uniform int u_has_base_tex;
uniform sampler2D u_base_tex;
uniform float u_alpha_cutoff;

void main()
{
#ifdef ALPHA_TEST
    float a = u_base_color.a * u_tint.a;
    if (u_has_base_tex == 1) a *= texture(u_base_tex, v_uv).a;
    if (a < u_alpha_cutoff) discard;
#endif
    vec3 n = normalize(v_view_normal);
    if (!gl_FrontFacing) n = -n;
    out_normal = vec4(n * 0.5 + 0.5, 1.0);
    out_depth = v_view_depth;
}
