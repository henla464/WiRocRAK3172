/*
 * Host unit test for the noise-floor trimming math (lbt_trimmed_mean() in
 * lbt.h): the trim fraction, the keep-at-least-one floor, and the
 * no-usable-samples fallback.
 *
 * Build:
 *   g++ -std=c++17 -Wall -Wextra -I. test/lbt_noise_test.cpp -o /tmp/lbt_noise_test
 */

#include <cstdio>
#include "lbt.h"

static int g_failures = 0;

#define CHECK(cond)                                                        \
    do {                                                                   \
        if (!(cond)) {                                                     \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);    \
            g_failures++;                                                  \
        }                                                                  \
    } while (0)

int main()
{
    /* No usable samples at all: the fixed fallback, not a divide-by-zero. */
    CHECK(lbt_trimmed_mean(nullptr, 0) == LBT_NOISE_FALLBACK_DBM);

    /* A single loud outlier among otherwise-flat readings is in the top
     * 25 %, so it is trimmed and the mean reflects only the quiet ones. */
    {
        int16_t samples[8] = { -100, -100, -100, -100, -100, -100, -100, -40 };
        CHECK(lbt_trimmed_mean(samples, 8) == -100);
    }

    /* All samples identical: trimming changes nothing. */
    {
        int16_t samples[4] = { -95, -95, -95, -95 };
        CHECK(lbt_trimmed_mean(samples, 4) == -95);
    }

    /* `used` too small for the trim fraction to drop anything (keep clamps
     * to at least 1): the single sample is the mean. */
    {
        int16_t samples[1] = { -80 };
        CHECK(lbt_trimmed_mean(samples, 1) == -80);
    }

    /* Order in the input must not matter: the function sorts in place. */
    {
        int16_t a[4] = { -90, -110, -100, -95 };
        int16_t b[4] = { -110, -90, -95, -100 };
        CHECK(lbt_trimmed_mean(a, 4) == lbt_trimmed_mean(b, 4));
    }

    if (g_failures) {
        std::printf("%d check(s) failed\n", g_failures);
        return 1;
    }
    std::printf("lbt_noise_test: all checks passed\n");
    return 0;
}
