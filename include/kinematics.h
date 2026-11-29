#ifndef FACTORY_KINEMATICS_H
#define FACTORY_KINEMATICS_H

/*
 * Forward and inverse kinematics of a six-axis serial manipulator.
 *
 * Each joint i owns a frame. Relative to its parent frame the joint frame is
 *     A_i(q_i) = T(offset_i) * R(axis_i, q_i)
 * and the end effector (tool centre point, TCP) is
 *     T_0^6 = Base * A_1(q1) * A_2(q2) * ... * A_6(q6) * T(tcp_offset).
 */

#include <stdbool.h>

#include "matrix.h"

#define KIN_DOF 6
#define KIN_FRAME_COUNT (KIN_DOF + 1) /* six joint frames plus the TCP frame */

typedef struct {
    Vec3 offset[KIN_DOF]; /* joint frame origin in its parent frame (rest pose) */
    Vec3 axis[KIN_DOF];   /* unit rotation axis in the joint frame */
    float min_angle[KIN_DOF];
    float max_angle[KIN_DOF];
    Vec3 tcp_offset;      /* TCP in the joint-6 frame */
} RobotGeometry;

typedef struct {
    int max_iterations;
    float damping;            /* lambda of damped least squares */
    float position_tolerance; /* metres */
    float rotation_tolerance; /* radians */
    float rotation_weight;    /* metres per radian when mixing errors */
    float max_step;           /* largest joint change per iteration, radians */
} IkParams;

typedef struct {
    bool converged;
    int iterations;
    float position_error;
    float rotation_error;
} IkResult;

/* Local joint transform A_i(q_i) = T(offset_i) * R(axis_i, q_i). */
Mat4 kin_joint_local(const RobotGeometry *g, int joint, float angle);

/* frames[i] = world transform of joint frame i (i < 6); frames[6] = TCP. */
void kin_forward(const RobotGeometry *g, Mat4 base, const float q[KIN_DOF], Mat4 frames[KIN_FRAME_COUNT]);
Mat4 kin_forward_tcp(const RobotGeometry *g, Mat4 base, const float q[KIN_DOF]);

/*
 * Geometric Jacobian J (6 x 6, row-major J[row][joint]).
 * Column i = [ z_i x (p_tcp - p_i) ; z_i ], where z_i is the world axis of
 * joint i and p_i its world position.
 */
void kin_jacobian(const RobotGeometry *g, Mat4 base, const float q[KIN_DOF], float J[6][KIN_DOF]);

/* Pose error between two frames: position (metres) and axis-angle orientation (radians). */
void kin_pose_error(Mat4 current, Mat4 target, Vec3 *position_error, Vec3 *rotation_error);

IkParams kin_default_ik_params(void);

/*
 * Damped least squares inverse kinematics:
 *   dq = J^T (J J^T + lambda^2 I)^-1 e
 * q is the starting guess on input and the solution on output. Joint limits
 * are enforced after every iteration.
 */
IkResult kin_inverse(const RobotGeometry *g, Mat4 base, Mat4 target, float q[KIN_DOF], const IkParams *params);

void kin_clamp_to_limits(const RobotGeometry *g, float q[KIN_DOF]);
bool kin_within_limits(const RobotGeometry *g, const float q[KIN_DOF]);

/* Solve the n x n system A x = b by Gaussian elimination with partial pivoting. */
bool kin_solve_linear(int n, float *A, float *b, float *x);

#endif
