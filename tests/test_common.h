#ifndef FACTORY_TEST_COMMON_H
#define FACTORY_TEST_COMMON_H

/* Minimal assertion helpers shared by the unit tests. Each test binary exits
 * with a non-zero status when any check fails, which CTest reports. */

#include <math.h>
#include <stdio.h>

static int g_checks = 0;
static int g_failures = 0;

#define CHECK(cond)                                                                     \
    do {                                                                                \
        ++g_checks;                                                                     \
        if (!(cond)) {                                                                  \
            ++g_failures;                                                               \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond);   \
        }                                                                               \
    } while (0)

#define CHECK_NEAR(a, b, eps)                                                           \
    do {                                                                                \
        ++g_checks;                                                                     \
        double va_ = (double)(a), vb_ = (double)(b);                                    \
        if (fabs(va_ - vb_) > (eps)) {                                                  \
            ++g_failures;                                                               \
            fprintf(stderr, "%s:%d: CHECK_NEAR failed: %s = %.6f, %s = %.6f\n",         \
                    __FILE__, __LINE__, #a, va_, #b, vb_);                              \
        }                                                                               \
    } while (0)

#define CHECK_VEC3(v, ex, ey, ez, eps)  \
    do {                                \
        CHECK_NEAR((v).x, (ex), (eps)); \
        CHECK_NEAR((v).y, (ey), (eps)); \
        CHECK_NEAR((v).z, (ez), (eps)); \
    } while (0)

#define RUN(test_fn)                \
    do {                            \
        int before_ = g_failures;   \
        test_fn();                  \
        printf("%-44s %s\n", #test_fn, g_failures == before_ ? "ok" : "FAILED"); \
    } while (0)

static int test_summary(const char *suite)
{
    printf("%s: %d checks, %d failures\n", suite, g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}

#endif
