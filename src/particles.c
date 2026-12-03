/*
 * particles.c - CPU integrator for welding sparks (see particles.h).
 */
#include "particles.h"

#include <math.h>
#include <string.h>

#define PARTICLE_GRAVITY 9.81f
#define PARTICLE_DRAG 1.6f          /* sparks are tiny: strong air drag */
#define PARTICLE_RESTITUTION 0.35f
#define PARTICLE_FRICTION 0.45f
#define PARTICLE_LIFE_MIN 0.35f
#define PARTICLE_LIFE_MAX 1.10f
#define PARTICLE_SIZE_MIN 0.004f
#define PARTICLE_SIZE_MAX 0.009f
#define PARTICLE_REST_SPEED 0.05f   /* below this after a bounce the spark dies */

static float rnd(ParticleSystem *ps)
{
    uint32_t x = ps->rng; /* xorshift32 */
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    ps->rng = x;
    return (float)(x >> 8) / 16777216.0f;
}

void particles_init(ParticleSystem *ps, uint32_t seed)
{
    memset(ps, 0, sizeof(*ps));
    ps->rng = seed ? seed : 1u;
    ps->gravity = vec3(0.0f, -PARTICLE_GRAVITY, 0.0f);
    ps->drag = PARTICLE_DRAG;
    ps->restitution = PARTICLE_RESTITUTION;
    ps->friction = PARTICLE_FRICTION;
}

void particles_add_plane(ParticleSystem *ps, float y, float x0, float x1, float z0, float z1)
{
    if (ps->plane_count >= PARTICLE_MAX_PLANES) return;
    ParticlePlane *pl = &ps->planes[ps->plane_count++];
    pl->y = y;
    pl->x0 = x0;
    pl->x1 = x1;
    pl->z0 = z0;
    pl->z1 = z1;
}

/* Unit vector inside a cone of half angle `spread` around unit `dir`. */
static Vec3 cone_dir(ParticleSystem *ps, Vec3 dir, float spread)
{
    Vec3 helper = fabsf(dir.y) < 0.9f ? vec3(0, 1, 0) : vec3(1, 0, 0);
    Vec3 u = vec3_normalize(vec3_cross(dir, helper));
    Vec3 v = vec3_cross(dir, u);
    float cos_max = cosf(spread);
    float c = 1.0f - rnd(ps) * (1.0f - cos_max); /* uniform over the cap */
    float s = sqrtf(fmaxf(0.0f, 1.0f - c * c));
    float phi = 2.0f * 3.14159265f * rnd(ps);
    return vec3_add(vec3_scale(dir, c), vec3_add(vec3_scale(u, s * cosf(phi)), vec3_scale(v, s * sinf(phi))));
}

void particles_emit(ParticleSystem *ps, Vec3 origin, Vec3 dir, float spread, float speed_min, float speed_max,
                    float rate, float dt)
{
    ps->emit_carry += rate * dt;
    int n = (int)ps->emit_carry;
    ps->emit_carry -= (float)n;
    Vec3 d = vec3_normalize(dir);
    for (int i = 0; i < n; ++i) {
        if (ps->count >= PARTICLE_CAPACITY) return;
        Particle *p = &ps->p[ps->count++];
        p->position = origin;
        float speed = speed_min + (speed_max - speed_min) * rnd(ps);
        p->velocity = vec3_scale(cone_dir(ps, d, spread), speed);
        p->age = 0.0f;
        p->life = PARTICLE_LIFE_MIN + (PARTICLE_LIFE_MAX - PARTICLE_LIFE_MIN) * rnd(ps);
        p->size = PARTICLE_SIZE_MIN + (PARTICLE_SIZE_MAX - PARTICLE_SIZE_MIN) * rnd(ps);
    }
}

static bool over_plane(const ParticlePlane *pl, Vec3 p)
{
    if (pl->x0 >= pl->x1) return true;
    return p.x >= pl->x0 && p.x <= pl->x1 && p.z >= pl->z0 && p.z <= pl->z1;
}

void particles_update(ParticleSystem *ps, float dt)
{
    int alive = 0;
    for (int i = 0; i < ps->count; ++i) {
        Particle p = ps->p[i];
        p.age += dt;
        if (p.age >= p.life) continue;
        Vec3 accel = vec3_sub(ps->gravity, vec3_scale(p.velocity, ps->drag));
        p.velocity = vec3_add(p.velocity, vec3_scale(accel, dt));
        Vec3 prev = p.position;
        p.position = vec3_add(p.position, vec3_scale(p.velocity, dt));
        bool dead = false;
        for (int k = 0; k < ps->plane_count; ++k) {
            const ParticlePlane *pl = &ps->planes[k];
            if (prev.y >= pl->y && p.position.y < pl->y && over_plane(pl, p.position)) {
                p.position.y = pl->y + (pl->y - p.position.y) * ps->restitution;
                p.velocity.y = -p.velocity.y * ps->restitution;
                p.velocity.x *= 1.0f - ps->friction;
                p.velocity.z *= 1.0f - ps->friction;
                if (vec3_length(p.velocity) < PARTICLE_REST_SPEED) dead = true;
            }
        }
        if (dead) continue;
        ps->p[alive++] = p;
    }
    ps->count = alive;
}

void particles_color(float t, float rgba[4])
{
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    /* white (t = 0) -> yellow (0.25) -> orange (0.6) -> dark red (1) */
    static const float keys[4][4] = {
        {0.00f, 6.0f, 5.6f, 4.8f}, {0.25f, 5.0f, 3.6f, 0.9f}, {0.60f, 3.2f, 1.1f, 0.15f}, {1.00f, 0.9f, 0.12f, 0.02f}};
    int k = 0;
    while (k < 2 && t > keys[k + 1][0]) ++k;
    float u = (t - keys[k][0]) / (keys[k + 1][0] - keys[k][0]);
    for (int c = 0; c < 3; ++c) rgba[c] = keys[k][c + 1] + (keys[k + 1][c + 1] - keys[k][c + 1]) * u;
    rgba[3] = 1.0f - t * t;
}
