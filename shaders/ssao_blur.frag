#version 330 core
// SSAO blur: 4x4 box (offsets -2..1, exactly one noise tile) weighted by depth
// similarity, so occlusion does not bleed across silhouettes.
out float frag_ao;

uniform sampler2D u_ao_tex;
uniform sampler2D u_depth_tex;
uniform float u_depth_tolerance; // relative depth difference where a neighbour's weight reaches 0
uniform float u_sky_depth;

#define MIN_TOLERANCE 0.05 // metres, for orthographic views with depth near 0

void main()
{
    ivec2 px = ivec2(gl_FragCoord.xy);
    ivec2 last = textureSize(u_ao_tex, 0) - 1;
    float dc = texelFetch(u_depth_tex, px, 0).r;
    if (dc >= u_sky_depth * 0.5) { frag_ao = 1.0; return; }
    float tol = max(abs(dc) * u_depth_tolerance, MIN_TOLERANCE);
    float sum = 0.0, wsum = 0.0;
    for (int y = -2; y < 2; ++y)
        for (int x = -2; x < 2; ++x) {
            ivec2 q = clamp(px + ivec2(x, y), ivec2(0), last);
            float w = max(0.0, 1.0 - abs(texelFetch(u_depth_tex, q, 0).r - dc) / tol);
            sum += texelFetch(u_ao_tex, q, 0).r * w;
            wsum += w;
        }
    frag_ao = wsum > 0.0 ? sum / wsum : texelFetch(u_ao_tex, px, 0).r;
}
