#version 330 core
// Additive light sheet: brightest at the emitter, with moving scan lines.
in vec2 v_uv;
out vec4 frag_color;
uniform vec3 u_color;
uniform float u_time;
uniform float u_intensity;
void main()
{
    float falloff = pow(1.0 - v_uv.y, 1.6);
    float lines = 0.55 + 0.45 * sin(v_uv.y * 90.0 - u_time * 12.0);
    float edge = smoothstep(0.0, 0.12, v_uv.x) * smoothstep(1.0, 0.88, v_uv.x);
    frag_color = vec4(u_color, falloff * lines * edge * u_intensity);
}
