#version 330 core
// Screen-space ambient occlusion (normal-oriented hemisphere).
// For each pixel: rebuild the view-space point p from linear depth, orient the
// kernel along the normal with a TBN whose tangent comes from the 4x4 noise
// (Gram-Schmidt), project each sample s = p + TBN k_i r to the screen and count
// it occluded when the stored scene depth there is nearer than s by more than
// the bias. The range check fades occluders far outside the radius.
in vec2 v_uv;
out float frag_ao;

#define KERNEL_SIZE 16

uniform sampler2D u_normal_tex;
uniform sampler2D u_depth_tex;
uniform sampler2D u_noise_tex;
uniform vec3 u_kernel[KERNEL_SIZE];
uniform mat4 u_projection;
uniform float u_radius;
uniform float u_bias;
uniform float u_power;
uniform float u_sky_depth;

// View-space point at screen uv with linear depth d (perspective or orthographic).
vec3 view_position(vec2 uv, float d)
{
    vec2 ndc = uv * 2.0 - 1.0;
    float w = u_projection[3][3] > 0.5 ? 1.0 : d;
    return vec3((ndc.x * w - u_projection[3][0]) / u_projection[0][0],
                (ndc.y * w - u_projection[3][1]) / u_projection[1][1], -d);
}

void main()
{
    ivec2 px = ivec2(gl_FragCoord.xy);
    float d = texelFetch(u_depth_tex, px, 0).r;
    if (d >= u_sky_depth * 0.5) { frag_ao = 1.0; return; }
    vec3 p = view_position(v_uv, d);
    vec3 n = normalize(texelFetch(u_normal_tex, px, 0).xyz * 2.0 - 1.0);
    vec3 rvec = texelFetch(u_noise_tex, px & 3, 0).xyz;
    vec3 t = rvec - n * dot(rvec, n);
    if (dot(t, t) < 1e-6) t = vec3(-n.y, n.x, 0.0);
    t = normalize(t);
    mat3 tbn = mat3(t, cross(n, t), n);

    float occlusion = 0.0;
    for (int i = 0; i < KERNEL_SIZE; ++i) {
        vec3 s = p + tbn * u_kernel[i] * u_radius;
        vec4 clip = u_projection * vec4(s, 1.0);
        if (clip.w <= 0.0) continue;
        vec2 suv = clip.xy / clip.w * 0.5 + 0.5;
        if (any(lessThan(suv, vec2(0.0))) || any(greaterThan(suv, vec2(1.0)))) continue;
        float scene_d = texture(u_depth_tex, suv).r;
        float range = smoothstep(0.0, 1.0, u_radius / max(abs(d - scene_d), 1e-4));
        occlusion += (scene_d <= -s.z - u_bias ? 1.0 : 0.0) * range;
    }
    frag_ao = pow(1.0 - occlusion / float(KERNEL_SIZE), u_power);
}
