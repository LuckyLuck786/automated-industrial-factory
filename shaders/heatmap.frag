#version 330 core
// Heat map colouring: bilinear sample of the presence grid, square-root
// normalisation, piecewise-linear ramp dark blue -> yellow -> red. Output is
// linear HDR (the scene target); tone mapping happens later in the composite.
in vec2 v_uv;
out vec4 frag_color;
uniform sampler2D u_grid;  // R32F presence, seconds
uniform float u_scale;     // 1 / normaliser
uniform float u_alpha;     // opacity of the hottest cells
uniform float u_threshold; // normalised level where cells become fully visible
uniform vec3 u_ramp[4];    // sRGB stops at t = 0, 1/3, 2/3, 1 (same table as the UI legend)

vec3 srgb_to_linear(vec3 c) { return pow(c, vec3(2.2)); }

void main()
{
    float v = texture(u_grid, v_uv).r * u_scale;
    float t = sqrt(clamp(v, 0.0, 1.0));
    if (t <= 0.0) discard;
    float x = t * 3.0;
    int i = min(int(x), 2);
    vec3 c = mix(u_ramp[i], u_ramp[i + 1], x - float(i));
    float a = u_alpha * smoothstep(0.0, u_threshold, t);
    frag_color = vec4(srgb_to_linear(c), a);
}
