/* Infeed loader motion and the jerk-limited AS/RS profile. */
#include "test_common.h"

#include "asrs.h"
#include "loader.h"

#define DT (1.0f / 120.0f)
#define SAFE_Y 1.6f
#define BELT_SPEED 0.35f

static void test_path_is_smooth(void)
{
    Vec3 a = vec3(-17.4f, 0.7f, -7.4f), b = vec3(-17.3f, 1.1f, -6.0f), p = a, v = vec3(0, 0, 0);
    float peak = 0.0f, jump = 0.0f;
    for (float t = DT; t <= LOADER_PART_MOVE_TIME; t += DT) {
        Vec3 q = loader_path(a, b, SAFE_Y, t, LOADER_PART_MOVE_TIME, BELT_SPEED);
        Vec3 w = vec3_scale(vec3_sub(q, p), 1.0f / DT);
        peak = fmaxf(peak, q.y);
        jump = fmaxf(jump, vec3_length(vec3_sub(w, v)));
        if (fabsf(q.z - a.z) > 0.01f && q.z < -6.9f) CHECK(q.y > 1.3f); /* above the tote rim before crossing it */
        p = q;
        v = w;
    }
    CHECK(peak <= SAFE_Y + 1e-4f);
    CHECK(jump < 0.12f); /* no velocity step: below 14 m/s^2 */
    CHECK_NEAR(v.x, BELT_SPEED, 0.02f); /* released at belt speed */
    CHECK_NEAR(v.y, 0.0f, 0.02f);
    Vec3 e = loader_path(a, b, SAFE_Y, LOADER_PART_MOVE_TIME, LOADER_PART_MOVE_TIME, BELT_SPEED);
    CHECK_NEAR(vec3_length(vec3_sub(e, b)), 0.0f, 1e-4f);
}

static void test_scurve(void)
{
    const float dist[] = {0.08f, 0.6f, 5.0f};
    for (int k = 0; k < 3; ++k) {
        float d = dist[k], T = asrs_scurve_time(d, ASRS_TRAVEL_VMAX, ASRS_TRAVEL_AMAX), prev = 0.0f, pv = 0.0f, pa = 0.0f;
        for (float t = DT; t < T; t += DT) {
            float s = asrs_scurve_distance(t, d, ASRS_TRAVEL_VMAX, ASRS_TRAVEL_AMAX);
            float v = (s - prev) / DT, acc = (v - pv) / DT;
            CHECK(s >= prev - 1e-5f);
            CHECK(v <= ASRS_TRAVEL_VMAX + 0.01f);
            CHECK(fabsf(acc - pa) < 0.35f); /* a trapezoid would step by amax = 2 */
            prev = s; pv = v; pa = acc;
        }
        CHECK_NEAR(prev, d, 0.002f);
    }
}

int main(void)
{
    RUN(test_path_is_smooth);
    RUN(test_scurve);
    return test_summary("loader");
}
