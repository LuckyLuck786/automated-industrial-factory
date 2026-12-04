#version 330 core
// Blinn-Phong shading with a shadowed key light, up to eight point lights,
// hemispherical ambient light, emissive surfaces and fog. Output is linear HDR:
// tone mapping and gamma happen in post_composite.frag (feature 10).
in vec3 v_world;
in vec3 v_normal;
in vec2 v_uv;
in vec4 v_light_clip;
in vec4 v_tangent; // feature 10
in vec4 v_csm_clip;    // feature 11: cascade 0
in float v_view_depth;
out vec4 frag_color;

#define MAX_POINT_LIGHTS 8

uniform vec4 u_base_color;
uniform float u_metallic;
uniform float u_roughness;
uniform vec3 u_emissive;
uniform int u_has_base_tex;
uniform sampler2D u_base_tex;
uniform int u_has_emissive_tex;
uniform sampler2D u_emissive_tex;
// feature 10: tangent-space normal map (linear RGB, +Y = up the image)
uniform int u_has_normal_tex;
uniform sampler2D u_normal_tex;
uniform float u_normal_scale;
uniform vec4 u_tint;
uniform float u_alpha_cutoff;  // ALPHA_TEST variant: discard below this (0 = never)

uniform vec3 u_camera_pos;
uniform vec3 u_sun_dir;        // direction the light travels
uniform vec3 u_sun_color;
uniform vec3 u_sky_ambient;
uniform vec3 u_ground_ambient;
uniform int u_point_count;
uniform vec3 u_point_pos[MAX_POINT_LIGHTS];
uniform vec3 u_point_color[MAX_POINT_LIGHTS];
uniform float u_point_range[MAX_POINT_LIGHTS];

uniform sampler2DShadow u_shadow_map;
uniform int u_shadows;
uniform float u_shadow_texel;
// feature 11: cascade 0 (near the camera, re-rendered each frame); u_shadow_map is cascade 1
uniform sampler2DShadow u_csm_map;
uniform int u_csm_on;
uniform float u_csm_split;     // view depth where cascade 1 takes over
uniform float u_csm_band;      // blend band before the split
uniform float u_csm_texel;
const int DEBUG_CASCADES = 11;
uniform vec3 u_fog_color;
uniform float u_fog_density;

uniform int u_enable_ambient;
uniform int u_enable_diffuse;
uniform int u_enable_specular;
uniform int u_debug_view;      // 0 shaded, 1 normals, 2 linear depth, 3 albedo, 4 AO only
uniform float u_near;
uniform float u_far;

// SSAO (feature 09): blurred half-resolution occlusion of the 3D viewport.
// Ambient light is multiplied by it, point-lamp diffuse by a fraction of it;
// sun diffuse and all specular highlights stay undarkened.
uniform sampler2D u_ao_tex;
uniform int u_ssao;          // 1 = apply the AO texture
uniform vec4 u_ao_viewport;  // viewport origin (pixels), 1 / width, 1 / height
const float AO_POINT_DIFFUSE_FRACTION = 0.5;

float ambient_occlusion()
{
    if (u_ssao == 0) return 1.0;
    return texture(u_ao_tex, (gl_FragCoord.xy - u_ao_viewport.xy) * u_ao_viewport.zw).r;
}

// 3x3 percentage-closer filtering. The comparison sampler returns the
// fraction of the 4 nearest shadow-map texels that are closer to the light.
float pcf(sampler2DShadow map, vec3 p, float texel, float bias)
{
    float sum = 0.0;
    for (int x = -1; x <= 1; ++x)
        for (int y = -1; y <= 1; ++y)
            sum += texture(map, vec3(p.xy + vec2(x, y) * texel, p.z - bias));
    return sum / 9.0;
}

bool inside_map(vec3 p) { return p.x >= 0.0 && p.x <= 1.0 && p.y >= 0.0 && p.y <= 1.0 && p.z <= 1.0; }

// feature 11: weight of cascade 0 (1 near the camera, 0 past the split, linear
// in the blend band); 0 when the point is outside cascade 0's map.
float cascade0_weight()
{
    if (u_csm_on == 0) return 0.0;
    vec3 p = v_csm_clip.xyz / v_csm_clip.w * 0.5 + 0.5;
    if (!inside_map(p)) return 0.0;
    return clamp((u_csm_split - v_view_depth) / u_csm_band, 0.0, 1.0);
}

float shadow_factor(vec3 n, vec3 l)
{
    if (u_shadows == 0) return 1.0;
    float bias = max(0.0012 * (1.0 - dot(n, l)), 0.0003);
    float w0 = cascade0_weight();
    float s0 = 1.0, s1 = 1.0;
    if (w0 > 0.0) s0 = pcf(u_csm_map, v_csm_clip.xyz / v_csm_clip.w * 0.5 + 0.5, u_csm_texel, bias);
    if (w0 < 1.0) {
        vec3 p = v_light_clip.xyz / v_light_clip.w * 0.5 + 0.5;
        if (inside_map(p)) s1 = pcf(u_shadow_map, p, u_shadow_texel, bias);
    }
    return mix(s1, s0, w0);
}

void main()
{
    vec4 base = u_base_color * u_tint;
    if (u_has_base_tex == 1) base *= texture(u_base_tex, v_uv);
#ifdef ALPHA_TEST
    // Only alpha-tested materials use this variant: a shader that can discard
    // stops tile-based GPUs from skipping hidden fragments.
    if (base.a < u_alpha_cutoff) discard;
#endif

    vec3 n = normalize(v_normal);
    if (!gl_FrontFacing) n = -n;
    // feature 10: normal mapping. TBN from the interpolated tangent, re-orthogonalised
    // against n (Gram-Schmidt); b = w (n x t). The map's xy is scaled by the strength.
    vec3 t_ortho = v_tangent.xyz - n * dot(n, v_tangent.xyz);
    if (u_has_normal_tex == 1 && dot(t_ortho, t_ortho) > 1e-10) {
        vec3 t = normalize(t_ortho);
        vec3 b = cross(n, t) * v_tangent.w;
        vec3 m = texture(u_normal_tex, v_uv).xyz * 2.0 - 1.0;
        m.xy *= u_normal_scale;
        n = normalize(t * m.x + b * m.y + n * max(m.z, 1e-3));
    }
    vec3 v = normalize(u_camera_pos - v_world);

    if (u_debug_view == 1) { frag_color = vec4(n * 0.5 + 0.5, 1.0); return; }
    if (u_debug_view == 2) {
        float z = gl_FragCoord.z * 2.0 - 1.0;
        float linear = (2.0 * u_near * u_far) / (u_far + u_near - z * (u_far - u_near));
        frag_color = vec4(vec3(1.0 - clamp(linear / 60.0, 0.0, 1.0)), 1.0);
        return;
    }
    if (u_debug_view == 3) { frag_color = vec4(pow(base.rgb, vec3(1.0 / 2.2)), 1.0); return; }
    float ao = ambient_occlusion();
    if (u_debug_view == 4) { frag_color = vec4(vec3(ao), 1.0); return; }
    float point_ao = mix(1.0, ao, AO_POINT_DIFFUSE_FRACTION);

    float metal = clamp(u_metallic, 0.0, 1.0);
    float rough = clamp(u_roughness, 0.05, 1.0);
    vec3 diffuse_color = base.rgb * (1.0 - metal);
    vec3 specular_color = mix(vec3(0.04), base.rgb, metal);
    // Roughness -> Blinn-Phong exponent, with the energy-conserving normalisation.
    float shininess = clamp(2.0 / pow(rough, 4.0) - 2.0, 2.0, 2048.0);
    float spec_norm = (shininess + 8.0) / (8.0 * 3.14159265);

    vec3 color = vec3(0.0);

    // Ambient: blend ground and sky colour by how much the normal faces up.
    if (u_enable_ambient == 1) {
        vec3 ambient = mix(u_ground_ambient, u_sky_ambient, n.y * 0.5 + 0.5);
        color += ambient * diffuse_color * ao;
        vec3 r = reflect(-v, n);
        vec3 env = mix(u_ground_ambient, u_sky_ambient * 1.6, clamp(r.y * 0.5 + 0.5, 0.0, 1.0));
        color += env * specular_color * (1.0 - 0.7 * rough) * ao;
    }

    // Key light: Lambert diffuse plus Blinn-Phong specular, both shadowed.
    vec3 l = normalize(-u_sun_dir);
    float ndl = max(dot(n, l), 0.0);
    float sh = shadow_factor(n, l);
    if (u_enable_diffuse == 1) color += diffuse_color * u_sun_color * ndl * sh;
    if (u_enable_specular == 1 && ndl > 0.0) {
        vec3 h = normalize(l + v);
        color += specular_color * u_sun_color * spec_norm * pow(max(dot(n, h), 0.0), shininess) * ndl * sh;
    }

    // High-bay lamps: smooth windowed distance falloff, (1 - (d/range)^2)^2.
    // A lamp out of range or behind the surface adds nothing, so it is skipped.
    for (int i = 0; i < u_point_count; ++i) {
        vec3 d = u_point_pos[i] - v_world;
        float dist2 = dot(d, d);
        float range2 = u_point_range[i] * u_point_range[i];
        if (dist2 >= range2) continue;
        vec3 pl = d * inversesqrt(max(dist2, 1e-8));
        float nl = dot(n, pl);
        if (nl <= 0.0) continue;
        float att = 1.0 - dist2 / range2;
        vec3 radiance = u_point_color[i] * (nl * att * att);
        if (u_enable_diffuse == 1) color += diffuse_color * radiance * point_ao;
        if (u_enable_specular == 1) {
            vec3 h = normalize(pl + v);
            color += specular_color * radiance * spec_norm * pow(max(dot(n, h), 0.0), shininess);
        }
    }

    vec3 emissive = u_emissive;
    if (u_has_emissive_tex == 1) emissive *= texture(u_emissive_tex, v_uv).rgb;
    color += emissive;

    float fog = 1.0 - exp(-u_fog_density * length(u_camera_pos - v_world));
    color = mix(color, u_fog_color, clamp(fog, 0.0, 1.0) * 0.6);

    // feature 11: cascade debug view, cascade 0 red, blend band yellow, cascade 1 blue
    if (u_debug_view == DEBUG_CASCADES) {
        float w0 = cascade0_weight();
        vec3 tint = w0 >= 1.0 ? vec3(1.0, 0.35, 0.3) : (w0 > 0.0 ? vec3(1.0, 0.9, 0.3) : vec3(0.35, 0.55, 1.0));
        color = color * tint + tint * 0.08;
    }

    frag_color = vec4(color, base.a); // linear HDR (feature 10)
}
