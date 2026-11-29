#version 330 core
// Final composite into the window's 3D viewport: linear HDR scene + floor
// reflections + bloom, then ACES tone mapping and display gamma.
in vec2 v_uv;
out vec4 frag_color;
uniform sampler2D u_scene;
uniform sampler2D u_bloom;
uniform sampler2D u_reflection;
uniform int u_tonemap;           // 0: debug views are shown as written
uniform int u_use_bloom;
uniform int u_use_reflection;
uniform float u_bloom_intensity;
uniform vec2 u_bloom_texel;
uniform float u_bloom_radius;
uniform vec2 u_reflection_texel;
uniform float u_reflection_blur; // texels, from the floor roughness

vec3 aces(vec3 x)
{
    const float a = 2.51, b = 0.03, c = 2.43, d = 0.59, e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
}

void main()
{
    vec3 hdr = texture(u_scene, v_uv).rgb;
    if (u_tonemap == 0) { frag_color = vec4(hdr, 1.0); return; }
    if (u_use_reflection == 1) {
        // Five-tap blur of the half-resolution reflection (rougher floor = wider).
        vec2 o = u_reflection_texel * u_reflection_blur;
        hdr += texture(u_reflection, v_uv).rgb * 0.4
             + (texture(u_reflection, v_uv + o).rgb + texture(u_reflection, v_uv - o).rgb
              + texture(u_reflection, v_uv + vec2(o.x, -o.y)).rgb + texture(u_reflection, v_uv + vec2(-o.x, o.y)).rgb) * 0.15;
    }
    if (u_use_bloom == 1) {
        vec2 o = u_bloom_texel * u_bloom_radius;
        vec3 b = texture(u_bloom, v_uv + vec2(-o.x, o.y)).rgb + texture(u_bloom, v_uv + vec2(o.x, o.y)).rgb
               + texture(u_bloom, v_uv + vec2(-o.x, -o.y)).rgb + texture(u_bloom, v_uv + vec2(o.x, -o.y)).rgb
               + 2.0 * (texture(u_bloom, v_uv + vec2(0.0, o.y)).rgb + texture(u_bloom, v_uv - vec2(0.0, o.y)).rgb
                      + texture(u_bloom, v_uv + vec2(o.x, 0.0)).rgb + texture(u_bloom, v_uv - vec2(o.x, 0.0)).rgb)
               + 4.0 * texture(u_bloom, v_uv).rgb;
        hdr += b / 16.0 * u_bloom_intensity;
    }
    frag_color = vec4(pow(aces(hdr), vec3(1.0 / 2.2)), 1.0);
}
