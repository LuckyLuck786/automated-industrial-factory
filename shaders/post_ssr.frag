#version 330 core
// Screen-space reflections for the floor plane only, at half resolution.
// 1. Reconstruct the view-space position from depth; keep pixels on y = floor.
// 2. Reflect the view ray about the floor normal.
// 3. March the ray in screen space: the end points are projected once and the
//    sample moves linearly in screen space; view-space z stays perspective-correct
//    by interpolating z/w and 1/w.
// 4. At the first sample behind the depth buffer, refine by binary search.
// 5. Weight = Fresnel (Schlick) x screen-edge fade x distance fade, capped.
in vec2 v_uv;
out vec4 frag_color;
uniform sampler2D u_color;
uniform sampler2D u_depth;
uniform mat4 u_projection;
uniform mat4 u_inv_projection;
uniform mat4 u_view;
uniform mat4 u_inv_view;
uniform float u_floor_y;
uniform float u_floor_tolerance;
uniform int u_steps;
uniform int u_refine_steps;
uniform float u_max_distance;
uniform float u_thickness;
uniform float u_edge_fade;
uniform float u_strength;
uniform float u_max_weight;
uniform float u_f0;

vec3 view_position(vec2 uv, float depth)
{
    vec4 p = u_inv_projection * vec4(vec3(uv, depth) * 2.0 - 1.0, 1.0);
    return p.xyz / p.w;
}

// View-space z of the depth buffer at uv (negative in front of the camera).
float scene_z(vec2 uv)
{
    return view_position(uv, texture(u_depth, uv).r).z;
}

float ray_z(float q0, float q1, float k0, float k1, float t) { return mix(q0, q1, t) / mix(k0, k1, t); }

void main()
{
    frag_color = vec4(0.0);
    float depth = texture(u_depth, v_uv).r;
    vec3 p0 = view_position(v_uv, depth);
    vec3 world = (u_inv_view * vec4(p0, 1.0)).xyz;
    // Facing test from the reconstructed surface rejects walls touching the floor.
    // (Derivatives are taken before any early return.)
    vec3 face = cross(dFdx(world), dFdy(world));
    if (depth >= 1.0 || abs(world.y - u_floor_y) > u_floor_tolerance) return;
    if (abs(face.y) < 0.9 * length(face)) return;

    vec3 n = normalize(mat3(u_view) * vec3(0.0, 1.0, 0.0));
    vec3 v = normalize(p0); // camera to surface
    vec3 r = reflect(v, n);
    float len = u_max_distance;
    if (r.z > 0.0) len = min(len, (-0.05 - p0.z) / r.z); // stay in front of the camera
    if (len <= 0.0) return;
    vec3 p1 = p0 + r * len;

    vec4 c0 = u_projection * vec4(p0, 1.0), c1 = u_projection * vec4(p1, 1.0);
    float k0 = 1.0 / c0.w, k1 = 1.0 / c1.w;
    vec2 s0 = c0.xy * k0 * 0.5 + 0.5, s1 = c1.xy * k1 * 0.5 + 0.5;
    float q0 = p0.z * k0, q1 = p1.z * k1;

    // Per-pixel offset of the steps (interleaved gradient noise) hides banding.
    float jitter = fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715))));
    float prev = 0.0, hit = -1.0;
    for (int i = 1; i <= u_steps; ++i) {
        float t = (float(i) - jitter) / float(u_steps);
        vec2 uv = mix(s0, s1, t);
        if (uv.x < 0.0 || uv.x > 1.0 || uv.y < 0.0 || uv.y > 1.0) break;
        float rz = ray_z(q0, q1, k0, k1, t);
        float sz = scene_z(uv);
        if (rz < sz && sz - rz < u_thickness) { hit = t; break; }
        prev = t;
    }
    if (hit < 0.0) return;
    float lo = prev, hi = hit;
    for (int i = 0; i < u_refine_steps; ++i) {
        float t = 0.5 * (lo + hi);
        if (ray_z(q0, q1, k0, k1, t) < scene_z(mix(s0, s1, t))) hi = t;
        else lo = t;
    }
    vec2 uv = mix(s0, s1, hi);
    if (texture(u_depth, uv).r >= 1.0) return; // the sky is not reflected

    vec2 edge = min(uv, 1.0 - uv) / u_edge_fade;
    float fade = clamp(min(edge.x, edge.y), 0.0, 1.0) * (1.0 - hi * hi);
    float cos_theta = clamp(dot(-v, n), 0.0, 1.0);
    float fresnel = u_f0 + (1.0 - u_f0) * pow(1.0 - cos_theta, 5.0);
    float w = min(u_strength * fresnel, u_max_weight) * fade;
    vec3 c = texture(u_color, uv).rgb * w;
    if (any(isnan(c)) || any(isinf(c))) c = vec3(0.0); // never spread a bad texel through the blur
    frag_color = vec4(c, 1.0);
}
