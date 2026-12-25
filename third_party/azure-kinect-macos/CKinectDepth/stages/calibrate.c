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

/* The per-column slope: one coefficient spread across the row's width. */
static double spatial_row_coeff(const kinect_calib_spatial_temp_t *spatial)
{
    return (double)spatial->row_temp_coeff[3] / (double)spatial->n_cols;
}

/* The intercept for one row: a quartic in the normalised row position, plus
 * the row slope and a constant. Only column_temp_coeff[5..9] take part.
 */
static double spatial_col_coeff(const kinect_calib_spatial_temp_t *spatial, uint32_t row)
{
    const double t = (double)(row + 1u) / (double)spatial->n_rows;
    const float *c = &spatial->column_temp_coeff[5];

    const double quartic = (double)c[0]
                         + (double)c[1] * t
                         + (double)c[2] * t * t
                         + (double)c[3] * t * t * t
                         + (double)c[4] * t * t * t * t;

    return quartic + spatial_row_coeff(spatial) + (double)spatial->row_temp_coeff[1];
}

double kinect_spatial_theta(const kinect_calib_spatial_temp_t *spatial,
                            double sensor_temp_c,
                            double p0_phase_rad,
                            uint32_t row,
                            uint32_t col)
{
    if (spatial == NULL || spatial->n_rows == 0 || spatial->n_cols == 0) {
        return 0.0;
    }

    const double temp_factor =
        (sensor_temp_c - (double)spatial->base_cal_temperature[0]) * KINECT_SPATIAL_TEMP_SCALE;

    const double slope     = spatial_row_coeff(spatial);
    const double intercept = spatial_col_coeff(spatial, row);

    return p0_phase_rad + temp_factor * ((double)col * slope + intercept);
}

void kinect_complex_rotate(double *r, double *i, double theta)
{
    if (r == NULL || i == NULL) {
        return;
    }
    const double c = cos(theta);
    const double s = sin(theta);
    const double r0 = *r;
    const double i0 = *i;
    *r = r0 * c - i0 * s;
    *i = r0 * s + i0 * c;
}

kinect_result_t kinect_stage_calibrate(const kinect_calib_spatial_temp_t *spatial,
                                       const float *p0_phase_rad,
                                       double sensor_temp_c,
                                       uint32_t width,
                                       uint32_t height,
                                       const double *in_r,
                                       const double *in_i,
                                       double *out_phase_rad,
                                       double *out_amplitude)
{
    if (spatial == NULL || p0_phase_rad == NULL || in_r == NULL || in_i == NULL ||
        out_phase_rad == NULL || out_amplitude == NULL || width == 0 || height == 0) {
        return KINECT_ERR_ARG;
    }
    if (spatial->n_cols != width || spatial->n_rows != height) {
        return KINECT_ERR_ARG;
    }

    const double temp_factor =
        (sensor_temp_c - (double)spatial->base_cal_temperature[0]) * KINECT_SPATIAL_TEMP_SCALE;
    const double slope = spatial_row_coeff(spatial);

    for (uint32_t row = 0; row < height; ++row) {
        /* The intercept depends only on the row, so it is hoisted; the column
         * term is then a running sum of one multiply per pixel.
         */
        const double intercept = spatial_col_coeff(spatial, row);
        const size_t base = (size_t)row * (size_t)width;

        for (uint32_t col = 0; col < width; ++col) {
            const size_t k = base + (size_t)col;

            const double theta = (double)p0_phase_rad[k]
                               + temp_factor * ((double)col * slope + intercept);

            double r = in_r[k];
            double i = in_i[k];
            kinect_complex_rotate(&r, &i, theta);

            out_phase_rad[k]  = wrap_two_pi(atan2(i, r));
            out_amplitude[k]  = hypot(r, i);
        }
    }

    return KINECT_OK;
}
