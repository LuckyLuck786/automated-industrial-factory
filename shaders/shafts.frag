#version 330 core
// Volumetric sun shafts (feature 11). The camera ray through this pixel is
// intersected with the shaft box (slab test in the box's unit-cube space) and with
// the hall, then ray-marched in SHAFT_STEPS steps. Each step looks up the
// whole-hall sun shadow map (cascade 1, machines and racks) and the roof occluder
// map (trusses and purlins, same light camera), so both cut the beam. In-scattering uses the Henyey-Greenstein phase function; animated 3D value
// noise makes drifting dust. Output: additive linear HDR radiance.
in vec3 v_world;
out vec4 frag_color;

uniform mat4 u_box_inverse;          // world -> unit cube
uniform vec3 u_camera_pos;
uniform vec3 u_sun_dir;              // direction the light travels
uniform vec3 u_sun_color;
uniform mat4 u_light_view_projection;
uniform sampler2DShadow u_shadow_map;
uniform sampler2DShadow u_roof_map;
uniform vec3 u_hall_min, u_hall_max;
uniform float u_time;
uniform float u_strength;            // scattering coefficient (1/m) times the sun fade

const int SHAFT_STEPS = 14;
const float HG_G = 0.35;             // mild forward scattering (dust)
const float PI = 3.14159265;
const float FLOOR_FADE = 2.5;        // beams fade out over the last metres above the floor
const float EDGE_FADE = 0.18;        // soft edges across the strip width (unit-cube fraction)
const float DUST_SCALE = 0.55;       // noise cells per metre
const vec3 DUST_DRIFT = vec3(0.12, -0.05, 0.08); // metres per second
const float SHADOW_BIAS = 0.0015;
// Soft limit on the added light, in units of the sun colour: views along a long
// beam stay a haze instead of a white-out. Linear for thin beams.
const float SHAFT_MAX = 0.08;

// Ray / axis-aligned box: entry and exit parameters (slab method).
vec2 slab(vec3 o, vec3 d, vec3 lo, vec3 hi)
{
    vec3 inv = 1.0 / d;
    vec3 t0 = (lo - o) * inv, t1 = (hi - o) * inv;
    vec3 tmin = min(t0, t1), tmax = max(t0, t1);
    return vec2(max(max(tmin.x, tmin.y), tmin.z), min(min(tmax.x, tmax.y), tmax.z));
}

float hash13(vec3 p)
{
    p = fract(p * 0.1031);
    p += dot(p, p.zyx + 31.32);
    return fract((p.x + p.y) * p.z);
}

// 3D value noise: random values on the integer lattice, smooth trilinear blend.
float value_noise(vec3 p)
{
    vec3 i = floor(p), f = fract(p);
    vec3 u = f * f * (3.0 - 2.0 * f);
    float a = mix(hash13(i), hash13(i + vec3(1, 0, 0)), u.x);
    float b = mix(hash13(i + vec3(0, 1, 0)), hash13(i + vec3(1, 1, 0)), u.x);
    float c = mix(hash13(i + vec3(0, 0, 1)), hash13(i + vec3(1, 0, 1)), u.x);
    float d = mix(hash13(i + vec3(0, 1, 1)), hash13(i + vec3(1, 1, 1)), u.x);
    return mix(mix(a, b, u.y), mix(c, d, u.y), u.z);
}

// Henyey-Greenstein phase, scaled by 4 pi so isotropic scattering is 1.
float phase_hg(float cos_theta)
{
    float g2 = HG_G * HG_G;
    return (1.0 - g2) / pow(1.0 + g2 - 2.0 * HG_G * cos_theta, 1.5);
}

void main()
{
    vec3 dir = normalize(v_world - u_camera_pos);
    // Box in unit-cube space (the affine map keeps the ray parameter t in metres).
    vec3 o = (u_box_inverse * vec4(u_camera_pos, 1.0)).xyz;
    vec3 d = mat3(u_box_inverse) * dir;
    vec2 tb = slab(o, d, vec3(0.0), vec3(1.0));
    vec2 th = slab(u_camera_pos, dir, u_hall_min, u_hall_max);
    float t0 = max(max(tb.x, th.x), 0.0), t1 = min(tb.y, th.y);
    if (t1 <= t0) discard;

    // Steps are spaced quadratically, t = t0 + (t1 - t0) u^2, so the near part of the
    // beam (where truss and purlin shadows are resolved on screen) gets the most
    // samples; each sample is weighted by its share of the interval, dt = 2 u du (t1 - t0).
    // Per-pixel jitter (interleaved gradient noise) hides the step banding.
    float jitter = fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715))));
    float du = 1.0 / float(SHAFT_STEPS);
    float sum = 0.0;
    for (int i = 0; i < SHAFT_STEPS; ++i) {
        float u = (float(i) + jitter) * du;
        float t = t0 + (t1 - t0) * u * u;
        float dt = 2.0 * u * du * (t1 - t0);
        vec3 p = u_camera_pos + dir * t;
        vec3 q = o + d * t;
        float edge = smoothstep(0.0, EDGE_FADE, q.y) * smoothstep(1.0, 1.0 - EDGE_FADE, q.y);
        float floor_fade = smoothstep(0.0, FLOOR_FADE, p.y - u_hall_min.y);
        vec4 lc = u_light_view_projection * vec4(p, 1.0);
        vec3 s = lc.xyz / lc.w * 0.5 + 0.5;
        vec3 sc = vec3(s.xy, s.z - SHADOW_BIAS);
        float lit = texture(u_shadow_map, sc) * texture(u_roof_map, sc);
        float dust = 0.45 + 1.1 * value_noise(p * DUST_SCALE + DUST_DRIFT * u_time);
        sum += lit * dust * edge * floor_fade * dt;
    }
    float phase = phase_hg(dot(u_sun_dir, -dir));
    float scattered = u_strength * phase * sum;
    vec3 radiance = u_sun_color * (SHAFT_MAX * (1.0 - exp(-scattered / SHAFT_MAX)));
    frag_color = vec4(radiance, 1.0);
}
