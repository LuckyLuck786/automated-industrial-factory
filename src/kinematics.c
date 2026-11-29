/*
 * kinematics.c - forward kinematics, the geometric Jacobian and damped least
 * squares (DLS) inverse kinematics for the six-axis robot.
 */
#include "kinematics.h"

#include <math.h>
#include <string.h>

#include "transformations.h"

Mat4 kin_joint_local(const RobotGeometry *g, int joint, float angle)
{
    Mat4 t = transform_translation_v(g->offset[joint]);
    Mat4 r = transform_rotation_axis(g->axis[joint], angle);
    return mat4_multiply(t, r);
}

/* Chain the joint transforms from the base outwards: F_i = F_(i-1) * A_i. */
void kin_forward(const RobotGeometry *g, Mat4 base, const float q[KIN_DOF], Mat4 frames[KIN_FRAME_COUNT])
{
    Mat4 current = base;
    for (int i = 0; i < KIN_DOF; ++i) {
        current = mat4_multiply(current, kin_joint_local(g, i, q[i]));
        frames[i] = current;
    }
    frames[KIN_DOF] = mat4_multiply(current, transform_translation_v(g->tcp_offset));
}

Mat4 kin_forward_tcp(const RobotGeometry *g, Mat4 base, const float q[KIN_DOF])
{
    Mat4 frames[KIN_FRAME_COUNT];
    kin_forward(g, base, q, frames);
    return frames[KIN_DOF];
}

void kin_jacobian(const RobotGeometry *g, Mat4 base, const float q[KIN_DOF], float J[6][KIN_DOF])
{
    Mat4 frames[KIN_FRAME_COUNT];
    kin_forward(g, base, q, frames);
    Vec3 p_tcp = mat4_get_translation(frames[KIN_DOF]);

    for (int i = 0; i < KIN_DOF; ++i) {
        /* The rotation R(axis, q) leaves its own axis unchanged, so the world
         * axis can be read from the joint frame after rotation. */
        Vec3 z = vec3_normalize(mat4_transform_direction(frames[i], g->axis[i]));
        Vec3 p = mat4_get_translation(frames[i]);
        Vec3 linear = vec3_cross(z, vec3_sub(p_tcp, p));
        J[0][i] = linear.x;
        J[1][i] = linear.y;
        J[2][i] = linear.z;
        J[3][i] = z.x;
        J[4][i] = z.y;
        J[5][i] = z.z;
    }
}

/*
 * Orientation error as a rotation vector: 0.5 * sum_k (c_k x t_k), where c_k
 * and t_k are the k-th axes of the current and target frames. It is zero when
 * the frames are aligned and points along the axis that would align them.
 */
void kin_pose_error(Mat4 current, Mat4 target, Vec3 *position_error, Vec3 *rotation_error)
{
    *position_error = vec3_sub(mat4_get_translation(target), mat4_get_translation(current));
    Vec3 e = vec3(0.0f, 0.0f, 0.0f);
    for (int k = 0; k < 3; ++k) {
        Vec3 c = mat4_get_column3(current, k);
        Vec3 t = mat4_get_column3(target, k);
        e = vec3_add(e, vec3_cross(c, t));
    }
    *rotation_error = vec3_scale(e, 0.5f);
}

IkParams kin_default_ik_params(void)
{
    IkParams p;
    p.max_iterations = 60;
    p.damping = 0.04f;
    p.position_tolerance = 0.0005f;
    p.rotation_tolerance = 0.002f;
    p.rotation_weight = 0.35f;
    p.max_step = 0.15f;
    return p;
}

void kin_clamp_to_limits(const RobotGeometry *g, float q[KIN_DOF])
{
    for (int i = 0; i < KIN_DOF; ++i) {
        if (q[i] < g->min_angle[i]) q[i] = g->min_angle[i];
        if (q[i] > g->max_angle[i]) q[i] = g->max_angle[i];
    }
}

bool kin_within_limits(const RobotGeometry *g, const float q[KIN_DOF])
{
    for (int i = 0; i < KIN_DOF; ++i)
        if (q[i] < g->min_angle[i] - 1e-5f || q[i] > g->max_angle[i] + 1e-5f) return false;
    return true;
}

bool kin_solve_linear(int n, float *A, float *b, float *x)
{
    /* Forward elimination with partial pivoting (A is row-major n x n). */
    for (int col = 0; col < n; ++col) {
        int pivot = col;
        float best = fabsf(A[col * n + col]);
        for (int r = col + 1; r < n; ++r) {
            float v = fabsf(A[r * n + col]);
            if (v > best) { best = v; pivot = r; }
        }
        if (best < 1e-12f) return false;
        if (pivot != col) {
            for (int c = 0; c < n; ++c) {
                float tmp = A[col * n + c];
                A[col * n + c] = A[pivot * n + c];
                A[pivot * n + c] = tmp;
            }
            float tmp = b[col]; b[col] = b[pivot]; b[pivot] = tmp;
        }
        for (int r = col + 1; r < n; ++r) {
            float f = A[r * n + col] / A[col * n + col];
            for (int c = col; c < n; ++c) A[r * n + c] -= f * A[col * n + c];
            b[r] -= f * b[col];
        }
    }
    /* Back substitution. */
    for (int r = n - 1; r >= 0; --r) {
        float s = b[r];
        for (int c = r + 1; c < n; ++c) s -= A[r * n + c] * x[c];
        x[r] = s / A[r * n + r];
    }
    return true;
}

IkResult kin_inverse(const RobotGeometry *g, Mat4 base, Mat4 target, float q[KIN_DOF], const IkParams *params)
{
    IkResult result = {false, 0, 0.0f, 0.0f};
    const float w = params->rotation_weight;
    const float lambda2 = params->damping * params->damping;

    for (int it = 0; it <= params->max_iterations; ++it) {
        Mat4 tcp = kin_forward_tcp(g, base, q);
        Vec3 ep, eo;
        kin_pose_error(tcp, target, &ep, &eo);
        result.iterations = it;
        result.position_error = vec3_length(ep);
        result.rotation_error = vec3_length(eo);
        if (result.position_error < params->position_tolerance &&
            result.rotation_error < params->rotation_tolerance) {
            result.converged = true;
            return result;
        }
        if (it == params->max_iterations) break;

        /* Weighted error e = [ep; w*eo] and Jacobian rows scaled the same way. */
        float e[6] = {ep.x, ep.y, ep.z, w * eo.x, w * eo.y, w * eo.z};
        float J[6][KIN_DOF];
        kin_jacobian(g, base, q, J);
        for (int c = 0; c < KIN_DOF; ++c) {
            J[3][c] *= w;
            J[4][c] *= w;
            J[5][c] *= w;
        }

        /* A = J J^T + lambda^2 I  (6 x 6, symmetric positive definite) */
        float A[36];
        for (int r = 0; r < 6; ++r) {
            for (int c = 0; c < 6; ++c) {
                float s = 0.0f;
                for (int k = 0; k < KIN_DOF; ++k) s += J[r][k] * J[c][k];
                A[r * 6 + c] = s + (r == c ? lambda2 : 0.0f);
            }
        }
        float y[6];
        if (!kin_solve_linear(6, A, e, y)) break;

        /* dq = J^T y, limited to max_step per iteration for stability. */
        float dq[KIN_DOF];
        float largest = 0.0f;
        for (int k = 0; k < KIN_DOF; ++k) {
            float s = 0.0f;
            for (int r = 0; r < 6; ++r) s += J[r][k] * y[r];
            dq[k] = s;
            if (fabsf(s) > largest) largest = fabsf(s);
        }
        float scale = largest > params->max_step ? params->max_step / largest : 1.0f;
        for (int k = 0; k < KIN_DOF; ++k) q[k] += dq[k] * scale;
        kin_clamp_to_limits(g, q);
    }
    return result;
}
