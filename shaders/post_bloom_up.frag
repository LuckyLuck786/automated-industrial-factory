#version 330 core
// Bloom upsample: 3x3 tent filter of the smaller level, added (GL_ONE, GL_ONE)
// onto the next larger level.
in vec2 v_uv;
out vec4 frag_color;
uniform sampler2D u_source;
uniform vec2 u_texel;   // one source texel
uniform float u_radius;
void main()
{
    vec2 o = u_texel * u_radius;
    vec3 s = texture(u_source, v_uv + vec2(-o.x, o.y)).rgb + texture(u_source, v_uv + vec2(o.x, o.y)).rgb
           + texture(u_source, v_uv + vec2(-o.x, -o.y)).rgb + texture(u_source, v_uv + vec2(o.x, -o.y)).rgb;
    s += 2.0 * (texture(u_source, v_uv + vec2(0.0, o.y)).rgb + texture(u_source, v_uv + vec2(0.0, -o.y)).rgb
              + texture(u_source, v_uv + vec2(-o.x, 0.0)).rgb + texture(u_source, v_uv + vec2(o.x, 0.0)).rgb);
    s += 4.0 * texture(u_source, v_uv).rgb;
    frag_color = vec4(s / 16.0, 1.0);
}
