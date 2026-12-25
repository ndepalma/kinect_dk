/* registration.c -- depth pixels into the colour camera's frame. */

#include "kinect_registration.h"
#include "kinect_stages.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

/* Whether a normalised ray of squared radius r2 falls within a camera's
 * metric_radius -- the radius the Brown-Conrady coefficients were fitted out
 * to. A value at or below 0.0001 means the calibration failed to estimate the
 * parameter rather than that no bound applies, and the reference substitutes
 * 1.7, which corresponds to roughly a 120 degree field of view. The connected
 * hardware's colour camera reports exactly 0, so this substitution is load
 * bearing rather than hypothetical. Ported from the Azure Kinect Sensor SDK
 * (MIT), src/calibration/calibration.c.
 */
static bool kinect_registration_within_metric_radius(double r2, double metric_radius)
{
    const double bound = metric_radius <= 0.0001 ? 1.7 : metric_radius;
    return r2 <= bound * bound;
}

kinect_result_t kinect_registration_build_xy_table(const kinect_camera_calib_t *depth,
                                                   uint32_t offset_x, uint32_t offset_y,
                                                   uint32_t grid_bin,
                                                   uint32_t width, uint32_t height,
                                                   double *out_xy, size_t out_capacity)
{
    if (depth == NULL || out_xy == NULL || width == 0 || height == 0 || grid_bin == 0) {
        return KINECT_ERR_ARG;
    }
    /* Divide rather than multiply by two: (uint64_t)width * height cannot
     * overflow, but doubling it can.
     */
    if ((uint64_t)width * (uint64_t)height > (uint64_t)(out_capacity / 2)) {
        return KINECT_ERR_ARG;
    }

    /* The depth window must sit inside the sensor the lens was calibrated on.
     * Written the same way as kinect_lens_cos_map's check, so byte-identical
     * arguments give the same verdict from both functions.
     */
    if ((uint64_t)grid_bin * ((uint64_t)width + offset_x) > (uint64_t)depth->geometry.calib_width ||
        (uint64_t)grid_bin * ((uint64_t)height + offset_y) > (uint64_t)depth->geometry.calib_height) {
        return KINECT_ERR_CALIBRATION;
    }

    /* A binned output pixel covers a grid_bin square of sensor pixels; its
     * centre sits half a block in from the block's first pixel. Same convention
     * as kinect_lens_cos_map.
     */
    const double half_bin = ((double)grid_bin - 1.0) / 2.0;

    /* One scan for the whole table: the branch limit is a property of the
     * lens coefficients, and every pixel here shares them. Mirrors the same
     * hoist in kinect_lens_cos_map.
     */
    const double limit_r2 = kinect_lens_branch_limit_r2(&depth->geometry);

    for (uint32_t row = 0; row < height; ++row) {
        const double v = ((double)row + (double)offset_y) * (double)grid_bin + half_bin;
        for (uint32_t col = 0; col < width; ++col) {
            const double u = ((double)col + (double)offset_x) * (double)grid_bin + half_bin;
            const size_t k = 2 * ((size_t)row * width + col);

            double x = 0.0, y = 0.0;
            if (kinect_lens_unproject_with_limit(&depth->geometry, u, v, limit_r2, &x, &y) != KINECT_OK) {
                /* Outside what the lens model describes -- the coefficients
                 * are extrapolation here. A pixel at the optical centre
                 * legitimately unprojects to the ray (0, 0), so (0, 0) cannot
                 * double as the unusable marker -- NaN is used instead, and
                 * is never a valid ray component.
                 */
                out_xy[k] = NAN;
                out_xy[k + 1] = NAN;
                continue;
            }
            out_xy[k] = x;
            out_xy[k + 1] = y;
        }
    }
    return KINECT_OK;
}

/* Shared by the single-point and whole-image paths: a ray plus a distance,
 * carried into the colour camera's frame and projected. *out_pc_z receives
 * pc[2], the depth along the COLOUR camera's optical axis -- the value a
 * caller must store if it wants to recover a 3D point later by unprojecting
 * with the colour intrinsics, as distinct from depth_mm, which is Z along the
 * depth camera's axis.
 */
static kinect_result_t project_ray(const kinect_registration_t *reg,
                                   double x, double y, double depth_mm,
                                   double *out_u, double *out_v, double *out_pc_z)
{
    const double pd[3] = { x * depth_mm, y * depth_mm, depth_mm };
    const double *r = reg->depth_to_color.rotation;
    const double *t = reg->depth_to_color.translation;

    const double pc[3] = {
        r[0] * pd[0] + r[1] * pd[1] + r[2] * pd[2] + t[0],
        r[3] * pd[0] + r[4] * pd[1] + r[5] * pd[2] + t[1],
        r[6] * pd[0] + r[7] * pd[1] + r[8] * pd[2] + t[2]
    };

    if (!(pc[2] > 0.0)) {
        return KINECT_ERR_CALIBRATION; /* behind the colour camera */
    }
    const double cx = pc[0] / pc[2];
    const double cy = pc[1] / pc[2];
    if (!kinect_registration_within_metric_radius(cx * cx + cy * cy, reg->color.metric_radius)) {
        return KINECT_ERR_CALIBRATION; /* outside what the colour calibration describes */
    }
    *out_pc_z = pc[2];
    return kinect_lens_project(&reg->color.geometry, cx, cy, out_u, out_v);
}

kinect_result_t kinect_registration_depth_to_color_point(const kinect_registration_t *reg,
                                                         double u, double v,
                                                         double depth_mm,
                                                         double *out_u, double *out_v)
{
    if (reg == NULL || out_u == NULL || out_v == NULL) {
        return KINECT_ERR_ARG;
    }
    if (!(depth_mm > 0.0)) {
        return KINECT_ERR_ARG;
    }

    double x = 0.0, y = 0.0;
    const kinect_result_t rc = kinect_lens_unproject(&reg->depth.geometry, u, v, &x, &y);
    if (rc != KINECT_OK) {
        return rc;
    }
    double pc_z = 0.0; /* unused here: this call keeps returning a pixel, not a depth */
    return project_ray(reg, x, y, depth_mm, out_u, out_v, &pc_z);
}

kinect_result_t kinect_registration_depth_to_color_image(const kinect_registration_t *reg,
                                                         const double *xy_table,
                                                         size_t xy_table_count,
                                                         const uint16_t *depth_mm,
                                                         uint32_t depth_width,
                                                         uint32_t depth_height,
                                                         uint16_t *out_depth_mm,
                                                         uint32_t color_width,
                                                         uint32_t color_height)
{
    if (reg == NULL || xy_table == NULL || depth_mm == NULL || out_depth_mm == NULL) {
        return KINECT_ERR_ARG;
    }
    if (depth_width == 0 || depth_height == 0 || color_width == 0 || color_height == 0) {
        return KINECT_ERR_ARG;
    }
    if ((uint64_t)depth_width * (uint64_t)depth_height >
        (uint64_t)(xy_table_count / 2)) {
        return KINECT_ERR_ARG;
    }

    /* Zero is "no measurement" downstream, so the frame starts empty rather
     * than holding whatever the caller's buffer arrived with.
     */
    memset(out_depth_mm, 0, (size_t)color_width * color_height * sizeof(uint16_t));

    for (uint32_t row = 0; row < depth_height; ++row) {
        for (uint32_t col = 0; col < depth_width; ++col) {
            const size_t k = (size_t)row * depth_width + col;
            const uint16_t d = depth_mm[k];
            if (d == 0) {
                continue;
            }

            const double x = xy_table[2 * k];
            const double y = xy_table[2 * k + 1];
            if (isnan(x) || isnan(y)) {
                /* Pixel outside the lens model. This is a fast path, not the
                 * thing that makes the marker safe: NaN propagates through
                 * project_ray, so pc_z would be NaN and the pc[2] > 0 test
                 * there rejects it anyway. Skipping here says so explicitly
                 * rather than resting on IEEE propagation, and spares the
                 * transform and projection.
                 */
                continue;
            }

            double u = 0.0, v = 0.0, pc_z = 0.0;
            if (project_ray(reg, x, y, (double)d, &u, &v, &pc_z) != KINECT_OK) {
                continue;
            }
            if (!isfinite(u) || !isfinite(v)) {
                /* A NaN operand makes every bounds comparison below false, so
                 * without this guard a NaN would fall through to the cast to
                 * size_t -- undefined behaviour in C. Practically unreachable
                 * given the finiteness kinect_lens_project and
                 * kinect_lens_unproject already guarantee on well-formed
                 * calibration data, but one line closes it off regardless.
                 */
                continue;
            }

            /* Pixel centres sit at integer coordinates, so rounding picks the
             * pixel a sample falls in.
             */
            const double ru = floor(u + 0.5);
            const double rv = floor(v + 0.5);
            if (ru < 0.0 || rv < 0.0 ||
                ru >= (double)color_width || rv >= (double)color_height) {
                continue;
            }

            /* The stored value is Z in the COLOUR camera's frame, not the
             * depth camera's -- that is what a caller unprojecting this pixel
             * with the colour intrinsics needs to recover a 3D point. Round
             * rather than truncate, and skip a value that does not fit
             * uint16_t rather than wrapping it: a wrapped value would read as
             * a plausible near surface instead of the out-of-range reading it
             * actually is. The floor is 1 rather than 0 because zero is this
             * buffer's "no measurement" marker: a sub-millimetre Z rounding to
             * zero would be indistinguishable from an unwritten pixel, and the
             * z-buffer below would let a farther sample overwrite it.
             */
            const double rounded_z = floor(pc_z + 0.5);
            if (!(rounded_z >= 1.0) || rounded_z > (double)UINT16_MAX) {
                continue;
            }
            const uint16_t z_mm = (uint16_t)rounded_z;

            const size_t out_k = (size_t)rv * color_width + (size_t)ru;
            /* Nearest wins, so a near surface occludes a far one whatever order
             * the scan happens to reach them in.
             */
            if (out_depth_mm[out_k] == 0 || z_mm < out_depth_mm[out_k]) {
                out_depth_mm[out_k] = z_mm;
            }
        }
    }
    return KINECT_OK;
}
