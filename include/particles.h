#ifndef FACTORY_PARTICLES_H
#define FACTORY_PARTICLES_H

/*
 * Small CPU particle system for welding sparks.
 *
 * Each particle is integrated with semi-implicit Euler:
 *     v += (g - k v) dt          (gravity and linear air drag)
 *     x += v dt
 * and bounces on horizontal planes (floor, table tops) with restitution e
 * and tangential friction mu: v_n' = -e v_n, v_t' = (1 - mu) v_t.
 * Particles live for a random lifetime; their colour ramps white -> yellow
 * -> orange -> dark red over the normalised age. The render side draws them
 * as velocity-aligned streaks with additive blending.
 *
 * Rendering-only state: it never feeds back into the simulation. It has its
 * own xorshift generator so a run of the emitter is still reproducible.
 */

#include <stdbool.h>
#include <stdint.h>

#include "matrix.h"

#define PARTICLE_CAPACITY 1024
#define PARTICLE_MAX_PLANES 4

typedef struct {
    Vec3 position, velocity;
    float age, life;
    float size;
} Particle;

typedef struct {
    float y;           /* plane height */
    float x0, x1, z0, z1; /* extent; a plane with x0 >= x1 is infinite (floor) */
} ParticlePlane;

typedef struct {
    Particle p[PARTICLE_CAPACITY];
    int count;
    uint32_t rng;
    float emit_carry;  /* fractional particles left over from the last step */
    Vec3 gravity;
    float drag;        /* 1/s */
    float restitution;
    float friction;
    ParticlePlane planes[PARTICLE_MAX_PLANES];
    int plane_count;
} ParticleSystem;

void particles_init(ParticleSystem *ps, uint32_t seed);
void particles_add_plane(ParticleSystem *ps, float y, float x0, float x1, float z0, float z1);

/* Emit `rate` particles per second from `origin` into a cone around `dir`
 * (half angle `spread`, radians) with speeds in [speed_min, speed_max]. */
void particles_emit(ParticleSystem *ps, Vec3 origin, Vec3 dir, float spread, float speed_min, float speed_max,
                    float rate, float dt);
void particles_update(ParticleSystem *ps, float dt);

/* Colour ramp over normalised age t in [0, 1]; rgb is HDR, a fades out. */
void particles_color(float t, float rgba[4]);

#endif
