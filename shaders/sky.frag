#version 330 core
// Industrial-estate sky: soft overcast gradient above, ground haze below.
in vec3 v_ray;
out vec4 frag_color;
void main()
{
    float y = normalize(v_ray).y;
    vec3 horizon = vec3(0.74, 0.77, 0.80);
    vec3 zenith = vec3(0.46, 0.58, 0.72);
    vec3 ground = vec3(0.30, 0.30, 0.31);
    vec3 c = y > 0.0 ? mix(horizon, zenith, pow(y, 0.6)) : mix(horizon, ground, pow(-y, 0.4));
    frag_color = vec4(c, 1.0);
}
