#version 330 core
// Sky by time of day (feature 11): zenith-to-horizon gradient, a warm glow around
// the sun near the horizon (sunset), and at night a dark blue sky with a faint star
// field. Colours come from daylight.c and are authored as display colour; feature 10
// writes linear HDR, so the result is converted back through the gamma and the
// inverse of the ACES curve used by post_composite.frag.
in vec3 v_ray;
out vec4 frag_color;

uniform vec3 u_zenith;
uniform vec3 u_horizon;
uniform vec3 u_ground;   // haze below the horizon (the fog colour)
uniform vec3 u_to_sun;   // unit vector towards the sun
uniform float u_night;   // 0 day .. 1 full night

const float GROUND_DARKEN = 0.45;
const float SUN_GLOW_POWER = 6.0;
const float SUN_GLOW_STRENGTH = 0.35;
const float STAR_CELLS = 220.0;     // star grid resolution per cube face
const float STAR_DENSITY = 0.012;   // fraction of cells holding a star
const float STAR_BRIGHTNESS = 0.55;
const float DISPLAY_MAX = 0.97;     // keep inside the invertible range of the ACES curve

vec3 inverse_aces(vec3 y)
{
    const float a = 2.51, b = 0.03, c = 2.43, d = 0.59, e = 0.14;
    // Solve y (c x^2 + d x + e) = a x^2 + b x for x >= 0.
    vec3 qa = y * c - a, qb = y * d - b, qc = y * e;
    return (-qb - sqrt(qb * qb - 4.0 * qa * qc)) / (2.0 * qa);
}

float hash12(vec2 p)
{
    vec3 q = fract(vec3(p.xyx) * 0.1031);
    q += dot(q, q.yzx + 33.33);
    return fract((q.x + q.y) * q.z);
}

// Stars on a grid over the dominant cube face of the view direction.
float stars(vec3 d)
{
    vec3 a = abs(d);
    vec2 uv = a.y >= a.x && a.y >= a.z ? d.xz / a.y : (a.x >= a.z ? d.yz / a.x : d.xy / a.z);
    vec2 cell = floor(uv * STAR_CELLS);
    float h = hash12(cell);
    if (h > STAR_DENSITY) return 0.0;
    vec2 centre = vec2(hash12(cell + 17.0), hash12(cell + 41.0)) * 0.6 + 0.2;
    float r = length(fract(uv * STAR_CELLS) - centre);
    return smoothstep(0.35, 0.0, r) * (0.4 + 0.6 * h / STAR_DENSITY);
}

void main()
{
    vec3 d = normalize(v_ray);
    float y = d.y;
    vec3 c = y > 0.0 ? mix(u_horizon, u_zenith, pow(y, 0.6))
                     : mix(u_horizon, u_ground * GROUND_DARKEN, pow(-y, 0.4));
    // Sunset: horizon glow towards the sun, strongest when the sun is low.
    float low_sun = 1.0 - smoothstep(0.0, 0.35, abs(u_to_sun.y));
    float glow = pow(max(dot(d, u_to_sun), 0.0), SUN_GLOW_POWER) * low_sun * (1.0 - u_night);
    c += vec3(1.0, 0.55, 0.25) * glow * SUN_GLOW_STRENGTH * (1.0 - smoothstep(0.0, 0.5, abs(y)));
    if (y > 0.0) c += vec3(STAR_BRIGHTNESS) * stars(d) * u_night * smoothstep(0.0, 0.15, y);
    c = clamp(c, 0.0, DISPLAY_MAX);
    frag_color = vec4(inverse_aces(pow(c, vec3(2.2))), 1.0);
}
