#version 330 core
// Additive spark streak: bright core, soft edges. Writes linear HDR; values
// above 1 are picked up by the bloom pass.
in vec4 v_color;
in float v_side;
out vec4 frag_color;
void main()
{
    float core = max(1.0 - v_side * v_side, 0.0);
    frag_color = vec4(v_color.rgb * (core * core * v_color.a), 1.0);
}
