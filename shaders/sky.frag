#version 330 core
// Industrial-estate sky: soft overcast gradient above, ground haze below.
// The gradient is authored as display colour; feature 10 writes linear HDR, so the
// colour is converted back through the gamma and the inverse of the ACES curve
// used by post_composite.frag (the sky looks the same as before).
in vec3 v_ray;
out vec4 frag_color;
vec3 inverse_aces(vec3 y)
{
    const float a = 2.51, b = 0.03, c = 2.43, d = 0.59, e = 0.14;
    // Solve y (c x^2 + d x + e) = a x^2 + b x for x >= 0.
    vec3 qa = y * c - a, qb = y * d - b, qc = y * e;
    return (-qb - sqrt(qb * qb - 4.0 * qa * qc)) / (2.0 * qa);
}

void main()
{
    float y = normalize(v_ray).y;
    vec3 horizon = vec3(0.74, 0.77, 0.80);
    vec3 zenith = vec3(0.46, 0.58, 0.72);
    vec3 ground = vec3(0.30, 0.30, 0.31);
    vec3 c = y > 0.0 ? mix(horizon, zenith, pow(y, 0.6)) : mix(horizon, ground, pow(-y, 0.4));
    frag_color = vec4(inverse_aces(pow(c, vec3(2.2))), 1.0);
}
