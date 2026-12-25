#include "kinect_stages.h"

#include <math.h>

/* How far out, and how finely, to hunt for the radial term's first branch. */
#define BRANCH_SCAN_MAX_R2  400.0
#define BRANCH_SCAN_STEP_R2 0.05
#define BRANCH_BISECTIONS   60

static double cubic_in_r2(double c0, double c1, double c2, double r2)
{
    return 1.0 + c0 * r2 + c1 * r2 * r2 + c2 * r2 * r2 * r2;
}

static double radial_numerator(const kinect_calib_geometry_t *g, double r2)
{
    return cubic_in_r2((double)g->k[0], (double)g->k[1], (double)g->k[2], r2);
}

static double radial_denominator(const kinect_calib_geometry_t *g, double r2)
{
    return cubic_in_r2((double)g->k[3], (double)g->k[4], (double)g->k[5], r2);
}

double kinect_lens_branch_limit_r2(const kinect_calib_geometry_t *g)
{
    if (g == NULL) {
        return 0.0;
    }

    /* Both cubics start at 1.0 at r2 = 0. Walk outward until one of them
     * changes sign; that radius is where the model stops being a function.
     */
    double prev = 0.0;
    for (double r2 = BRANCH_SCAN_STEP_R2; r2 <= BRANCH_SCAN_MAX_R2; r2 += BRANCH_SCAN_STEP_R2) {
        if (radial_numerator(g, r2) <= 0.0 || radial_denominator(g, r2) <= 0.0) {
            double lo = prev, hi = r2;
            for (int i = 0; i < BRANCH_BISECTIONS; ++i) {
                const double mid = 0.5 * (lo + hi);
                if (radial_numerator(g, mid) <= 0.0 || radial_denominator(g, mid) <= 0.0) {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            return 0.5 * (lo + hi);
        }
        prev = r2;
    }

    return BRANCH_SCAN_MAX_R2;
}

kinect_result_t kinect_lens_project(const kinect_calib_geometry_t *g,
                                    double x, double y,
                                    double *out_u, double *out_v)
{
    if (g == NULL || out_u == NULL || out_v == NULL) {
        return KINECT_ERR_ARG;
    }

    const double r2 = x * x + y * y;
    const double den = radial_denominator(g, r2);
    if (!isfinite(den) || fabs(den) < 1e-12) {
        return KINECT_ERR_CALIBRATION;
    }
    const double d = radial_numerator(g, r2) / den;

    const double p1 = (double)g->p1;
    const double p2 = (double)g->p2;

    const double xd = x * d + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x) + (double)g->codx;
    const double yd = y * d + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y + (double)g->cody;

    *out_u = (double)g->fx * xd + (double)g->cx;
    *out_v = (double)g->fy * yd + (double)g->cy;

    return KINECT_OK;
}

/* The unprojection proper, given a branch limit the caller already knows.
 *
 * The limit depends only on the lens coefficients, never on the pixel, so a
 * caller sweeping a whole frame scans for it once instead of once per pixel.
 */
kinect_result_t kinect_lens_unproject_with_limit(const kinect_calib_geometry_t *g,
                                                 double u, double v,
                                                 double limit_r2,
                                                 double *out_x, double *out_y)
{
    if (g == NULL || out_x == NULL || out_y == NULL) {
        return KINECT_ERR_ARG;
    }
    if ((double)g->fx == 0.0 || (double)g->fy == 0.0) {
        return KINECT_ERR_CALIBRATION;
    }

    const double xd = (u - (double)g->cx) / (double)g->fx - (double)g->codx;
    const double yd = (v - (double)g->cy) / (double)g->fy - (double)g->cody;

    const double p1 = (double)g->p1;
    const double p2 = (double)g->p2;

    double x = xd;
    double y = yd;
    int converged = 0;

    for (int iter = 0; iter < KINECT_UNPROJECT_MAX_ITERS; ++iter) {
        /* Keep every iterate inside the range where the radial term is still a
         * function; otherwise the iteration can settle on a mirror solution
         * that projects to the same pixel from the wrong side of the branch.
         */
        double r2 = x * x + y * y;
        if (r2 > limit_r2 && r2 > 0.0) {
            const double pull = sqrt(limit_r2 / r2);
            x *= pull;
            y *= pull;
            r2 = limit_r2;
        }

        const double den = radial_denominator(g, r2);
        if (!isfinite(den) || fabs(den) < 1e-12) {
            return KINECT_ERR_CALIBRATION;
        }
        const double d = radial_numerator(g, r2) / den;
        if (!isfinite(d) || fabs(d) < 1e-12) {
            return KINECT_ERR_CALIBRATION;
        }

        const double tangential_x = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
        const double tangential_y = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;

        const double next_x = (xd - tangential_x) / d;
        const double next_y = (yd - tangential_y) / d;

        const double moved = fabs(next_x - x) + fabs(next_y - y);
        x = next_x;
        y = next_y;

        if (moved < KINECT_UNPROJECT_TOLERANCE) {
            converged = 1;
            break;
        }
    }

    if (!converged || !isfinite(x) || !isfinite(y)) {
        return KINECT_ERR_CALIBRATION;
    }

    /* Converging is not enough: confirm the answer maps back to the pixel it
     * came from. A mirror solution passes the first test and fails this one.
     */
    double check_u = 0.0, check_v = 0.0;
    const kinect_result_t rc = kinect_lens_project(g, x, y, &check_u, &check_v);
    if (rc != KINECT_OK) {
        return rc;
    }
    const double err_x = (check_u - u) / (double)g->fx;
    const double err_y = (check_v - v) / (double)g->fy;
    if (fabs(err_x) > KINECT_UNPROJECT_FORWARD_TOLERANCE ||
        fabs(err_y) > KINECT_UNPROJECT_FORWARD_TOLERANCE) {
        return KINECT_ERR_CALIBRATION;
    }

    *out_x = x;
    *out_y = y;
    return KINECT_OK;
}

kinect_result_t kinect_lens_unproject(const kinect_calib_geometry_t *g,
                                      double u, double v,
                                      double *out_x, double *out_y)
{
    if (g == NULL) {
        return KINECT_ERR_ARG;
    }
    return kinect_lens_unproject_with_limit(g, u, v, kinect_lens_branch_limit_r2(g), out_x, out_y);
}

kinect_result_t kinect_lens_cos_map(const kinect_calib_geometry_t *g,
                                    uint32_t offset_x, uint32_t offset_y,
                                    uint32_t grid_bin,
                                    uint32_t width, uint32_t height,
                                    double *out_cos, size_t out_capacity)
{
    if (g == NULL || out_cos == NULL || width == 0 || height == 0 || grid_bin == 0) {
        return KINECT_ERR_ARG;
    }

    const size_t count = (size_t)width * (size_t)height;
    if (out_capacity < count) {
        return KINECT_ERR_ARG;
    }

    /* The depth window must sit inside the sensor the lens was calibrated on. */
    if ((uint64_t)grid_bin * ((uint64_t)width + offset_x) > (uint64_t)g->calib_width ||
        (uint64_t)grid_bin * ((uint64_t)height + offset_y) > (uint64_t)g->calib_height) {
        return KINECT_ERR_CALIBRATION;
    }

    /* A binned output pixel covers a grid_bin square of sensor pixels; its
     * centre sits half a block in from the block's first pixel.
     */
    const double half_bin = ((double)grid_bin - 1.0) / 2.0;

    /* One scan for the whole frame: the branch limit is a property of the lens
     * coefficients, and every pixel here shares them.
     */
    const double limit_r2 = kinect_lens_branch_limit_r2(g);

    for (uint32_t row = 0; row < height; ++row) {
        const double v_sensor = ((double)row + (double)offset_y) * (double)grid_bin + half_bin;
        for (uint32_t col = 0; col < width; ++col) {
            const double u_sensor = ((double)col + (double)offset_x) * (double)grid_bin + half_bin;

            double x = 0.0, y = 0.0;
            const size_t k = (size_t)row * (size_t)width + (size_t)col;

            if (kinect_lens_unproject_with_limit(g, u_sensor, v_sensor, limit_r2, &x, &y) != KINECT_OK) {
                /* Outside what the lens model describes. Zero marks the pixel
                 * unusable without failing the whole calibration.
                 */
                out_cos[k] = 0.0;
                continue;
            }

            out_cos[k] = 1.0 / sqrt(1.0 + x * x + y * y);
        }
    }

    return KINECT_OK;
}

kinect_result_t kinect_stage_project(const double *radial_mm,
                                     const double *cos_alpha,
                                     size_t count,
                                     double *out_z_mm)
{
    if (radial_mm == NULL || cos_alpha == NULL || out_z_mm == NULL || count == 0) {
        return KINECT_ERR_ARG;
    }

    for (size_t k = 0; k < count; ++k) {
        out_z_mm[k] = (cos_alpha[k] > 0.0) ? radial_mm[k] * cos_alpha[k] : 0.0;
    }

    return KINECT_OK;
}
