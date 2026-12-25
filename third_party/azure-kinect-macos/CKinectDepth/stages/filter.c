#include "kinect_stages.h"

#include <math.h>

#define TWO_PI (2.0 * 3.14159265358979323846)

/* Wrap an angle into [0, 2*pi). fmod alone leaves negatives negative. */
static double wrap_two_pi(double angle)
{
    double wrapped = fmod(angle, TWO_PI);
    if (wrapped < 0.0) {
        wrapped += TWO_PI;
    }
    return wrapped;
}

kinect_result_t kinect_filter_default_params(kinect_depth_mode_t mode,
                                             kinect_filter_params_t *out)
{
    if (out == NULL) {
        return KINECT_ERR_ARG;
    }

    /* The device's per-mode AB-sum threshold. The confidence floor used below
     * is twice it; the reference carried separate centre and neighbour copies
     * of that floor which were always equal to each other, so this plan keeps
     * just the one.
     */
    double ab_sum_threshold;
    switch (mode) {
    case KINECT_MODE_NFOV_2X2BINNED: ab_sum_threshold = 4.0; break;
    case KINECT_MODE_NFOV_UNBINNED:  ab_sum_threshold = 8.0; break;
    case KINECT_MODE_WFOV_2X2BINNED: ab_sum_threshold = 7.0; break;
    case KINECT_MODE_WFOV_UNBINNED:  ab_sum_threshold = 9.0; break;
    default:
        /* PASSIVE_IR carries no phase field, so there is nothing to filter. */
        return KINECT_ERR_ARG;
    }

    out->window         = 5;
    out->gaussian_sigma = 10.0;
    out->exp_term       = 5.0;
    out->edge_threshold = 5.0;
    out->low_ab         = 2.0 * ab_sum_threshold;
    out->ab_scale       = KINECT_AB_SCALE;

    return KINECT_OK;
}

size_t kinect_stage_filter_scratch_count(uint32_t width, uint32_t height)
{
    /* Three planes: the unit phase vector's two components, plus scaled
     * amplitude. Every plane is width * height doubles.
     */
    return (size_t)3u * (size_t)width * (size_t)height;
}

kinect_result_t kinect_stage_filter(const kinect_filter_params_t *params,
                                    const double *phase_rad,
                                    const double *amplitude,
                                    uint32_t width,
                                    uint32_t height,
                                    double *out_phase_rad,
                                    uint8_t *inout_invalid,
                                    double *scratch,
                                    size_t scratch_count)
{
    if (params == NULL || phase_rad == NULL || amplitude == NULL ||
        out_phase_rad == NULL || scratch == NULL || width == 0 || height == 0) {
        return KINECT_ERR_ARG;
    }
    if (params->window == 0 || (params->window % 2u) == 0u ||
        params->window > KINECT_FILTER_MAX_WINDOW) {
        return KINECT_ERR_ARG;
    }
    if (scratch_count < kinect_stage_filter_scratch_count(width, height)) {
        return KINECT_ERR_ARG;
    }

    const size_t count = (size_t)width * (size_t)height;

    /* Read the whole field into scratch before writing anything, so
     * out_phase_rad may alias phase_rad.
     */
    double *ux = scratch;
    double *uy = scratch + count;
    double *ab = scratch + 2u * count;

    for (size_t k = 0; k < count; ++k) {
        /* A pixel with no signal gets the zero vector: it contributes nothing
         * to any neighbour's average and pulls the result in no direction it
         * never actually measured.
         */
        if (amplitude[k] > 0.0) {
            ux[k] = cos(phase_rad[k]);
            uy[k] = sin(phase_rad[k]);
        } else {
            ux[k] = 0.0;
            uy[k] = 0.0;
        }
        ab[k] = amplitude[k] * params->ab_scale;
    }

    /* Normalised spatial Gaussian, small enough to live on the stack. */
    const int half = (int)(params->window / 2u);
    double kernel[KINECT_FILTER_MAX_WINDOW][KINECT_FILTER_MAX_WINDOW];
    double kernel_sum = 0.0;
    const double two_sigma_sq = 2.0 * params->gaussian_sigma * params->gaussian_sigma;
    for (int dy = -half; dy <= half; ++dy) {
        for (int dx = -half; dx <= half; ++dx) {
            const double r2 = (double)(dx * dx + dy * dy);
            const double w = exp(-r2 / two_sigma_sq);
            kernel[dy + half][dx + half] = w;
            kernel_sum += w;
        }
    }
    for (int dy = 0; dy < (int)params->window; ++dy) {
        for (int dx = 0; dx < (int)params->window; ++dx) {
            kernel[dy][dx] /= kernel_sum;
        }
    }

    const double falloff = -0.5 * params->exp_term;
    /* The centre's own cosine with itself is always 1; folding it into the
     * threshold here keeps the accumulator loop branch-free.
     */
    const double edge_sum_threshold = params->edge_threshold - 1.0;

    for (uint32_t y = 0; y < height; ++y) {
        for (uint32_t x = 0; x < width; ++x) {
            const size_t c = (size_t)y * (size_t)width + (size_t)x;

            const double camp = ab[c];
            const double cx = ux[c];
            const double cy = uy[c];

            /* An unconfident centre has no reading worth defending, so it
             * stops suppressing disagreeing neighbours and just averages them.
             */
            const double a = (camp <= params->low_ab) ? 0.0 : falloff;

            double sum_x = 0.0;
            double sum_y = 0.0;
            double agreement = 1.0; /* the centre's own contribution */

            for (int dy = -half; dy <= half; ++dy) {
                for (int dx = -half; dx <= half; ++dx) {
                    const double kw = kernel[dy + half][dx + half];

                    if (dx == 0 && dy == 0) {
                        /* Centre tap: full weight, no falloff. */
                        sum_x += cx * camp * kw;
                        sum_y += cy * camp * kw;
                        continue;
                    }

                    const int inner = (dx >= -1 && dx <= 1 && dy >= -1 && dy <= 1);
                    const long long nx = (long long)x + dx;
                    const long long ny = (long long)y + dy;

                    if (nx < 0 || nx >= (long long)width ||
                        ny < 0 || ny >= (long long)height) {
                        /* Outside the frame contributes no weight, and counts
                         * as full agreement: a border is not a depth edge.
                         */
                        if (inner) {
                            agreement += 1.0;
                        }
                        continue;
                    }

                    const size_t n = (size_t)ny * (size_t)width + (size_t)nx;
                    const double nux = ux[n];
                    const double nuy = uy[n];
                    const double namp = ab[n];

                    const double cosd = cx * nux + cy * nuy;
                    if (inner) {
                        agreement += cosd;
                    }

                    /* An unconfident neighbour is not evidence of disagreement
                     * -- it is not suppressed -- but its own tiny amplitude
                     * already keeps it from moving the result much.
                     */
                    const double w = (a == 0.0 || namp <= params->low_ab)
                                    ? 1.0
                                    : exp(a * (1.0 - cosd));

                    sum_x += nux * namp * kw * w;
                    sum_y += nuy * namp * kw * w;
                }
            }

            out_phase_rad[c] = (sum_x == 0.0 && sum_y == 0.0)
                              ? wrap_two_pi(phase_rad[c])
                              : wrap_two_pi(atan2(sum_y, sum_x));

            if (inout_invalid != NULL &&
                agreement < edge_sum_threshold &&
                camp > params->low_ab) {
                inout_invalid[c] = 1u;
            }
        }
    }

    return KINECT_OK;
}
