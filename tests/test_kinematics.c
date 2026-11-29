/* Unit tests: forward kinematics against hand-computed poses, the geometric
 * Jacobian against finite differences, and damped least squares IK. */
#include "kinematics.h"
#include "transformations.h"
#include "test_common.h"

/* Test fixture with the same structure as the factory robot:
 * J1 yaw (Y), J2 shoulder, J3 elbow, J5 wrist pitch (-Z), J4 / J6 rolls (X). */
static RobotGeometry fixture(void)
{
    RobotGeometry g;
    Vec3 offsets[KIN_DOF] = {{0, 0.37f, 0}, {0.20f, 0.45f, 0}, {0, 0.90f, 0},
                             {0.30f, 0.12f, 0}, {0.62f, 0, 0}, {0.14f, 0, 0}};
    Vec3 axes[KIN_DOF] = {{0, 1, 0}, {0, 0, -1}, {0, 0, -1}, {1, 0, 0}, {0, 0, -1}, {1, 0, 0}};
    float lo[KIN_DOF] = {-3.2f, -1.2f, -2.2f, -3.1f, -2.2f, -6.1f};
    float hi[KIN_DOF] = {3.2f, 1.8f, 2.6f, 3.1f, 2.2f, 6.1f};
    for (int i = 0; i < KIN_DOF; ++i) {
        g.offset[i] = offsets[i];
        g.axis[i] = axes[i];
        g.min_angle[i] = lo[i];
        g.max_angle[i] = hi[i];
    }
    g.tcp_offset = vec3(0.26f, 0, 0);
    return g;
}

static void test_fk_zero_pose(void)
{
    RobotGeometry g = fixture();
    float q[KIN_DOF] = {0};
    Vec3 p = mat4_get_translation(kin_forward_tcp(&g, mat4_identity(), q));
    /* Horizontal: 0.20 + 0.30 + 0.62 + 0.14 + 0.26; vertical: 0.37 + 0.45 + 0.90 + 0.12 */
    CHECK_VEC3(p, 1.52f, 1.84f, 0.0f, 1e-5f);
}

static void test_fk_base_rotation(void)
{
    RobotGeometry g = fixture();
    float q[KIN_DOF] = {DEG2RAD(90.0f), 0, 0, 0, 0, 0};
    /* R_y(90) turns +X into -Z. */
    CHECK_VEC3(mat4_get_translation(kin_forward_tcp(&g, mat4_identity(), q)), 0.0f, 1.84f, -1.52f, 1e-5f);
}

static void test_fk_shoulder(void)
{
    RobotGeometry g = fixture();
    float q[KIN_DOF] = {0, DEG2RAD(90.0f), 0, 0, 0, 0};
    /* Upper arm horizontal (+X), forearm pointing down (-Y). */
    CHECK_VEC3(mat4_get_translation(kin_forward_tcp(&g, mat4_identity(), q)), 1.22f, -0.50f, 0.0f, 1e-5f);
}

static void test_fk_wrist_down(void)
{
    RobotGeometry g = fixture();
    float q[KIN_DOF] = {0, 0, 0, 0, DEG2RAD(90.0f), 0};
    Mat4 tcp = kin_forward_tcp(&g, mat4_identity(), q);
    CHECK_VEC3(mat4_get_translation(tcp), 1.12f, 1.44f, 0.0f, 1e-5f);
    /* The tool approach axis (local +X) now points straight down. */
    CHECK_VEC3(mat4_get_column3(tcp, 0), 0.0f, -1.0f, 0.0f, 1e-5f);
}

static void test_fk_with_base_transform(void)
{
    RobotGeometry g = fixture();
    float q[KIN_DOF] = {0.3f, 0.2f, -0.4f, 0.5f, 0.6f, -0.7f};
    Mat4 base = mat4_multiply(transform_translation(4, 0, -6), transform_rotation_y(1.0f));
    Mat4 world = kin_forward_tcp(&g, base, q);
    Mat4 local = kin_forward_tcp(&g, mat4_identity(), q);
    CHECK(mat4_near_equal(world, mat4_multiply(base, local), 1e-5f));
}

static void test_jacobian_matches_finite_difference(void)
{
    RobotGeometry g = fixture();
    float q[KIN_DOF] = {0.4f, 0.3f, -0.5f, 0.2f, 1.0f, -0.3f};
    float J[6][KIN_DOF];
    kin_jacobian(&g, mat4_identity(), q, J);
    const float h = 1e-3f;
    for (int i = 0; i < KIN_DOF; ++i) {
        float qp[KIN_DOF], qm[KIN_DOF];
        for (int k = 0; k < KIN_DOF; ++k) qp[k] = qm[k] = q[k];
        qp[i] += h;
        qm[i] -= h;
        Vec3 pp = mat4_get_translation(kin_forward_tcp(&g, mat4_identity(), qp));
        Vec3 pm = mat4_get_translation(kin_forward_tcp(&g, mat4_identity(), qm));
        Vec3 d = vec3_scale(vec3_sub(pp, pm), 0.5f / h);
        CHECK_NEAR(J[0][i], d.x, 2e-3f);
        CHECK_NEAR(J[1][i], d.y, 2e-3f);
        CHECK_NEAR(J[2][i], d.z, 2e-3f);
    }
}

static void test_ik_recovers_fk_pose(void)
{
    RobotGeometry g = fixture();
    IkParams params = kin_default_ik_params();
    params.max_iterations = 200;
    const float solutions[4][KIN_DOF] = {
        {0.5f, 0.4f, -0.3f, 0.2f, 1.2f, 0.1f},
        {-1.0f, 0.1f, 0.4f, -0.3f, 0.9f, 0.5f},
        {2.0f, 0.6f, 0.2f, 0.4f, 1.4f, -0.6f},
        {-2.4f, -0.2f, -0.6f, 0.1f, 0.7f, 1.0f},
    };
    for (int s = 0; s < 4; ++s) {
        Mat4 target = kin_forward_tcp(&g, mat4_identity(), solutions[s]);
        float q[KIN_DOF];
        for (int k = 0; k < KIN_DOF; ++k) q[k] = solutions[s][k] + ((k % 2) ? 0.25f : -0.25f);
        IkResult r = kin_inverse(&g, mat4_identity(), target, q, &params);
        CHECK(r.converged);
        CHECK(r.position_error < 1e-3f);
        CHECK(kin_within_limits(&g, q));
    }
}

static void test_ik_pick_pose_from_home(void)
{
    /* Typical factory task: gripper pointing down over a conveyor at 1.45 m. */
    RobotGeometry g = fixture();
    IkParams params = kin_default_ik_params();
    params.max_iterations = 300;
    Vec3 pos = vec3(-1.45f, 1.0f, 0.0f);
    Vec3 x = vec3(0, -1, 0), z = vec3(1, 0, 0);
    Mat4 target = transform_from_basis(x, vec3_cross(z, x), z, pos);
    float q[KIN_DOF] = {0, 0, 0, 0, DEG2RAD(90.0f), 0};
    IkResult r = kin_inverse(&g, mat4_identity(), target, q, &params);
    CHECK(r.converged);
    Mat4 reached = kin_forward_tcp(&g, mat4_identity(), q);
    Vec3 p = mat4_get_translation(reached);
    CHECK_VEC3(p, pos.x, pos.y, pos.z, 1e-3f);
}

static void test_ik_unreachable_respects_limits(void)
{
    RobotGeometry g = fixture();
    IkParams params = kin_default_ik_params();
    Mat4 target = transform_translation(6.0f, 1.0f, 0.0f);
    float q[KIN_DOF] = {0};
    IkResult r = kin_inverse(&g, mat4_identity(), target, q, &params);
    CHECK(!r.converged);
    CHECK(kin_within_limits(&g, q));
}

static void test_linear_solver(void)
{
    float A[9] = {2, 1, -1, -3, -1, 2, -2, 1, 2};
    float b[3] = {8, -11, -3};
    float x[3];
    CHECK(kin_solve_linear(3, A, b, x));
    CHECK_VEC3(vec3(x[0], x[1], x[2]), 2, 3, -1, 1e-5f);
}

int main(void)
{
    RUN(test_fk_zero_pose);
    RUN(test_fk_base_rotation);
    RUN(test_fk_shoulder);
    RUN(test_fk_wrist_down);
    RUN(test_fk_with_base_transform);
    RUN(test_jacobian_matches_finite_difference);
    RUN(test_ik_recovers_fk_pose);
    RUN(test_ik_pick_pose_from_home);
    RUN(test_ik_unreachable_respects_limits);
    RUN(test_linear_solver);
    return test_summary("test_kinematics");
}
