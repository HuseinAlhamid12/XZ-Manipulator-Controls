#ifndef XZ_TEST_UTIL_H
#define XZ_TEST_UTIL_H

/*
 * Minimal host test harness. System headers come first: xz_types.h poisons
 * malloc/free/..., so nothing that declares them may be included afterwards.
 */

#include <inttypes.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h> /* IWYU pragma: export */

#include "xz_types.h" /* IWYU pragma: export */

static unsigned g_checks;
static unsigned g_failures;

#define XZ_CHECK(cond)                                                                       \
    do {                                                                                     \
        ++g_checks;                                                                          \
        if (!(cond)) {                                                                       \
            ++g_failures;                                                                    \
            (void)fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond);   \
        }                                                                                    \
    } while (0)

#define XZ_CHECK_EQ(actual, expected)                                                        \
    do {                                                                                     \
        const intmax_t xz_act_ = (intmax_t)(actual);                                         \
        const intmax_t xz_exp_ = (intmax_t)(expected);                                       \
        ++g_checks;                                                                          \
        if (xz_act_ != xz_exp_) {                                                            \
            ++g_failures;                                                                    \
            (void)fprintf(stderr, "%s:%d: CHECK_EQ failed: %s == %s (got %" PRIdMAX          \
                                  ", want %" PRIdMAX ")\n",                                  \
                          __FILE__, __LINE__, #actual, #expected, xz_act_, xz_exp_);         \
        }                                                                                    \
    } while (0)

/* True iff every bit of `mask` is set in `value`. */
#define XZ_CHECK_BITS(value, mask)                                                           \
    do {                                                                                     \
        const uint32_t xz_val_ = (uint32_t)(value);                                          \
        const uint32_t xz_msk_ = (uint32_t)(mask);                                           \
        ++g_checks;                                                                          \
        if ((xz_val_ & xz_msk_) != xz_msk_) {                                                \
            ++g_failures;                                                                    \
            (void)fprintf(stderr, "%s:%d: CHECK_BITS failed: %s has 0x%08" PRIX32            \
                                  ", missing 0x%08" PRIX32 "\n",                             \
                          __FILE__, __LINE__, #value, xz_val_, xz_msk_ & ~xz_val_);          \
        }                                                                                    \
    } while (0)

/* True iff no bit of `mask` is set in `value`. */
#define XZ_CHECK_NO_BITS(value, mask)                                                        \
    do {                                                                                     \
        const uint32_t xz_val_ = (uint32_t)(value);                                          \
        const uint32_t xz_msk_ = (uint32_t)(mask);                                           \
        ++g_checks;                                                                          \
        if ((xz_val_ & xz_msk_) != 0U) {                                                     \
            ++g_failures;                                                                    \
            (void)fprintf(stderr, "%s:%d: CHECK_NO_BITS failed: %s has 0x%08" PRIX32         \
                                  ", unexpected 0x%08" PRIX32 "\n",                          \
                          __FILE__, __LINE__, #value, xz_val_, xz_val_ & xz_msk_);           \
        }                                                                                    \
    } while (0)

#define XZ_RUN(test_fn)                                                                      \
    do {                                                                                     \
        const unsigned xz_before_ = g_failures;                                              \
        test_fn();                                                                           \
        (void)printf("  [%s] %s\n", (g_failures == xz_before_) ? " ok " : "FAIL", #test_fn); \
    } while (0)

static inline int xz_test_finish(const char *suite)
{
    (void)printf("%s: %u checks, %u failures\n", suite, g_checks, g_failures);
    return (g_failures == 0U) ? 0 : 1;
}

#endif /* XZ_TEST_UTIL_H */
