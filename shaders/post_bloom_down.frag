#version 330 core
// Bloom downsample: 13-tap filter (Jimenez 2014). The first level also applies
// the soft-knee bright pass and a Karis average (each 2x2 group weighted by
// 1 / (1 + luma)) so single bright pixels do not flicker.
in vec2 v_uv;
out vec4 frag_color;
uniform sampler2D u_source;
uniform vec2 u_texel;      // one source texel
uniform int u_prefilter;
uniform float u_threshold;
uniform float u_knee;

float luma(vec3 c) { return dot(c, vec3(0.2126, 0.7152, 0.0722)); }

// Soft knee: nothing passes below threshold - knee, everything above the
// threshold passes its excess, with a quadratic blend in between.
vec3 bright_pass(vec3 c)
{
    float b = max(c.r, max(c.g, c.b));
    float soft = clamp(b - u_threshold + u_knee, 0.0, 2.0 * u_knee);
    soft = soft * soft / (4.0 * u_knee + 1e-4);
    return c * (max(soft, b - u_threshold) / max(b, 1e-4));
}

vec3 tap(float x, float y) { return texture(u_source, v_uv + vec2(x, y) * u_texel).rgb; }

void main()
{
    vec3 a = tap(-2.0, 2.0), b = tap(0.0, 2.0), c = tap(2.0, 2.0);
    vec3 d = tap(-1.0, 1.0), e = tap(1.0, 1.0);
    vec3 f = tap(-2.0, 0.0), g = tap(0.0, 0.0), h = tap(2.0, 0.0);
    vec3 i = tap(-1.0, -1.0), j = tap(1.0, -1.0);
    vec3 k = tap(-2.0, -2.0), l = tap(0.0, -2.0), m = tap(2.0, -2.0);
    // Five overlapping 2x2 boxes: the inner one weighs 0.5, the four corner ones 0.125.
    vec3 q[5] = vec3[5]((d + e + i + j) * 0.25, (a + b + f + g) * 0.25, (b + c + g + h) * 0.25,
                        (f + g + k + l) * 0.25, (g + h + l + m) * 0.25);
    float w[5] = float[5](0.5, 0.125, 0.125, 0.125, 0.125);
    vec3 sum = vec3(0.0);
    float wsum = 0.0;
    for (int n = 0; n < 5; ++n) {
        vec3 s = q[n];
        // A NaN or Inf texel would otherwise spread over a whole bloom block.
        if (any(isnan(s)) || any(isinf(s))) s = vec3(0.0);
        float wn = w[n];
        if (u_prefilter == 1) {
            s = bright_pass(s);
            wn /= 1.0 + luma(s);
        }
        sum += s * wn;
        wsum += wn;
    }
    frag_color = vec4(sum / wsum, 1.0);
}
