#ifndef FACTORY_TANGENTS_H
#define FACTORY_TANGENTS_H

/*
 * Per-vertex tangent frames for normal mapping (no OpenGL, part of factory_core).
 *
 * For each triangle with edges e1 = p1 - p0, e2 = p2 - p0 and texture-coordinate
 * deltas (du1, dv1), (du2, dv2):
 *     T = (e1 dv2 - e2 dv1) / det,   B = (e2 du1 - e1 du2) / det,
 *     det = du1 dv2 - du2 dv1
 * i.e. T = dP/du and B = dP/dv. The per-triangle vectors are summed into the
 * three vertices (larger triangles weigh more), then each vertex tangent is made
 * orthogonal to its normal by Gram-Schmidt, t = normalize(T - n (n.T)), and the
 * handedness w = sign((n x t) . B) is stored so the shader rebuilds the
 * bitangent as b = w (n x t). Mirrored UVs therefore get w = -1.
 */

#include <stdbool.h>
#include <stddef.h>

#include "matrix.h"

#define TANGENT_UV_DET_EPSILON 1e-12f /* triangles with a smaller UV area are skipped */
#define TANGENT_LENGTH_EPSILON 1e-8f  /* below this a tangent is treated as missing */

/* Gram-Schmidt step for one vertex: accumulated T and B against unit normal n.
 * Returns (t.x, t.y, t.z, w). When T is zero or parallel to n, an arbitrary unit
 * vector perpendicular to n is used and w = +1. */
Vec4 tangent_orthonormalize(Vec3 n, Vec3 t_sum, Vec3 b_sum);

/*
 * Interleaved vertices: vertex i's position starts at pos[i * stride], its normal
 * at nrm[i * stride], its uv at uv[i * stride] and its output tangent (4 floats)
 * at tan[i * stride]; stride is in floats. Returns false (with a message) on
 * invalid input such as an index out of range.
 */
bool tangents_compute(int vertex_count, size_t stride, const float *pos, const float *nrm, const float *uv,
                      int index_count, const unsigned *indices, float *tan);

#endif
