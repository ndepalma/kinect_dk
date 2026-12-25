#include "kinect_stages.h"

#include <math.h>

/* The reference waveform for tap t sits at -(offset + t * 120 degrees). The
 * sign is the sensor's convention: a target further away delays the return,
 * which advances the recovered phase.
 */
#define TAP_STEP_RAD (2.0 * 3.14159265358979323846 / 3.0)

double kinect_temp_poly(const float coeffs[8], const kinect_frame_temps_t *temps)
{
    if (coeffs == NULL || temps == NULL) {
        return 0.0;
    }

    const double s = temps->sensor_temp_c * KINECT_TEMP_POLY_SCALE;
    const double a = temps->laser_temp0_c * KINECT_TEMP_POLY_SCALE;
    const double b = temps->laser_temp1_c * KINECT_TEMP_POLY_SCALE;

    return (double)coeffs[0]
         + (double)coeffs[1] * s
         + (double)coeffs[2] * a
         + (double)coeffs[3] * b
         + (double)coeffs[4] * a * a
         + (double)coeffs[5] * b * b
         + (double)coeffs[6] * a * a * a
         + (double)coeffs[7] * b * b * b;
}

kinect_result_t kinect_demod_basis(const double cap_gain[3],
                                   const double cap_phase_off[3],
                                   uint32_t binning_shift,
                                   kinect_demod_basis_t *out_basis)
{
    if (cap_gain == NULL || cap_phase_off == NULL || out_basis == NULL) {
        return KINECT_ERR_ARG;
    }

    /* Forward model, one row per tap: tap = a[t][0]*R + a[t][1]*I. */
    double a[3][2];
    for (int t = 0; t < 3; ++t) {
        const double ref = -(cap_phase_off[t] + (double)t * TAP_STEP_RAD);
        a[t][0] = cap_gain[t] * cos(ref);
        a[t][1] = cap_gain[t] * sin(ref);
    }

    /* Normal equations: 2x2, symmetric. */
    double m00 = 0.0, m01 = 0.0, m11 = 0.0;
    for (int t = 0; t < 3; ++t) {
        m00 += a[t][0] * a[t][0];
        m01 += a[t][0] * a[t][1];
        m11 += a[t][1] * a[t][1];
    }

    const double det = m00 * m11 - m01 * m01;
    if (!isfinite(det) || fabs(det) < 1e-12) {
        return KINECT_ERR_CALIBRATION;
    }

    const double inv00 =  m11 / det;
    const double inv01 = -m01 / det;
    const double inv11 =  m00 / det;

    /* pinv = (A^T A)^-1 A^T, a 2x3 matrix. */
    double pinv[2][3];
    for (int t = 0; t < 3; ++t) {
        pinv[0][t] = inv00 * a[t][0] + inv01 * a[t][1];
        pinv[1][t] = inv01 * a[t][0] + inv11 * a[t][1];
    }

    /* Renormalise so the recovered magnitude is independent of the calibrated
     * gains, then undo the summing gain that host binning introduced. Both
     * factors scale R and I equally, so neither can move the phase.
     */
    const double ab_scale = hypot(pinv[0][0], pinv[1][0]);
    if (!isfinite(ab_scale) || ab_scale < 1e-12) {
        return KINECT_ERR_CALIBRATION;
    }

    const double scale = 1.0 / (ab_scale * (double)(1u << binning_shift));
    for (int t = 0; t < 3; ++t) {
        out_basis->r[t] = pinv[0][t] * scale;
        out_basis->i[t] = pinv[1][t] * scale;
    }

    return KINECT_OK;
}

kinect_result_t kinect_stage_demodulate(const kinect_demod_basis_t *basis,
                                        const int32_t *tap0,
                                        const int32_t *tap1,
                                        const int32_t *tap2,
                                        size_t count,
                                        double *out_r,
                                        double *out_i)
{
    if (basis == NULL || tap0 == NULL || tap1 == NULL || tap2 == NULL ||
        out_r == NULL || out_i == NULL || count == 0) {
        return KINECT_ERR_ARG;
    }

    const double r0 = basis->r[0], r1 = basis->r[1], r2 = basis->r[2];
    const double i0 = basis->i[0], i1 = basis->i[1], i2 = basis->i[2];

    for (size_t k = 0; k < count; ++k) {
        const double t0 = (double)tap0[k];
        const double t1 = (double)tap1[k];
        const double t2 = (double)tap2[k];
        out_r[k] = t0 * r0 + t1 * r1 + t2 * r2;
        out_i[k] = t0 * i0 + t1 * i1 + t2 * i2;
    }

    return KINECT_OK;
}
