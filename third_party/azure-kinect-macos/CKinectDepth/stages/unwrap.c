#include "kinect_stages.h"

#include <math.h>

#define TWO_PI (2.0 * 3.14159265358979323846)

double kinect_unambiguous_range_mm(uint32_t freq_raw_10khz)
{
    if (freq_raw_10khz == 0u) {
        return 0.0;
    }
    const double freq_hz = (double)freq_raw_10khz * 10000.0;
    /* Out and back, so the round trip covers twice the distance. */
    return (KINECT_SPEED_OF_LIGHT_IN_AIR / (2.0 * freq_hz)) * 1000.0;
}

static uint32_t gcd_u32(uint32_t a, uint32_t b)
{
    while (b != 0u) {
        const uint32_t t = a % b;
        a = b;
        b = t;
    }
    return a;
}

uint32_t kinect_wrap_search_count(const uint32_t freq_raw_10khz[3])
{
    if (freq_raw_10khz == NULL) {
        return 0u;
    }
    const uint32_t g = gcd_u32(gcd_u32(freq_raw_10khz[0], freq_raw_10khz[1]),
                               freq_raw_10khz[2]);
    if (g == 0u) {
        return 0u;
    }
    return freq_raw_10khz[2] / g;
}

kinect_result_t kinect_stage_unwrap(const double *phase0,
                                    const double *phase1,
                                    const double *phase2,
                                    const uint32_t freq_raw_10khz[3],
                                    size_t count,
                                    double *out_radial_mm)
{
    if (phase0 == NULL || phase1 == NULL || phase2 == NULL ||
        freq_raw_10khz == NULL || out_radial_mm == NULL || count == 0) {
        return KINECT_ERR_ARG;
    }

    double range[3];
    for (int f = 0; f < 3; ++f) {
        range[f] = kinect_unambiguous_range_mm(freq_raw_10khz[f]);
        if (range[f] <= 0.0) {
            return KINECT_ERR_ARG;
        }
    }

    const uint32_t search_count = kinect_wrap_search_count(freq_raw_10khz);
    if (search_count == 0u) {
        return KINECT_ERR_ARG;
    }

    const double *phase[3] = { phase0, phase1, phase2 };

    for (size_t k = 0; k < count; ++k) {
        /* Each frequency's wrapped distance: what it would report if the target
         * were inside its first cycle.
         */
        const double w0 = phase[0][k] / TWO_PI * range[0];
        const double w1 = phase[1][k] / TWO_PI * range[1];
        const double w2 = phase[2][k] / TWO_PI * range[2];

        /* The coarsest frequency has the fewest candidates, so it drives the
         * search. search_count is at least 1 (a zero count was rejected above),
         * so the loop always scores at least one candidate and always assigns
         * best; the initializer is there so the invariant cannot rot into
         * reading an uninitialized double if that guard ever moves.
         */
        double best = w2;
        double best_residual = -1.0;

        for (uint32_t n2 = 0; n2 < search_count; ++n2) {
            const double candidate = w2 + (double)n2 * range[2];

            /* The rung of each fine ladder nearest this candidate. */
            const double d0 = w0 + round((candidate - w0) / range[0]) * range[0];
            const double d1 = w1 + round((candidate - w1) / range[1]) * range[1];

            const double e0 = candidate - d0;
            const double e1 = candidate - d1;
            const double residual = e0 * e0 + e1 * e1;

            if (best_residual < 0.0 || residual < best_residual) {
                best_residual = residual;
                /* Averaging the three agreeing estimates recovers some of the
                 * fine frequencies' precision.
                 */
                best = (candidate + d0 + d1) / 3.0;
            }
        }

        out_radial_mm[k] = best;
    }

    return KINECT_OK;
}
