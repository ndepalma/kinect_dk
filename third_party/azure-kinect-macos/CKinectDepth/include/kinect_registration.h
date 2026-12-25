/* kinect_registration.h -- mapping depth pixels into the colour camera's frame.
 *
 * The lens models come from the device's extrinsic calibration document, which
 * is JSON and is parsed in Swift; this header is the shape those values take
 * once they reach the C maths. Distances are millimetres, matching the rest of
 * the pipeline -- the JSON states translations in metres, and converting is the
 * parser's job.
 */
#ifndef KINECT_REGISTRATION_H
#define KINECT_REGISTRATION_H

#include "kinect_calibration.h"
#include "kinect_depth.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    kinect_calib_geometry_t geometry;  /* pixels, on the sensor's own grid */
    double metric_radius;              /* normalised-ray radius the lens model was fitted to.
                                         * <= 0.0001 means the calibration failed to estimate
                                         * this parameter, and a bound of 1.7 (~120 degree FoV)
                                         * is substituted. The real hardware's colour camera
                                         * reports exactly 0, so this is not a hypothetical case. */
} kinect_camera_calib_t;

/* Row-major rotation; translation in millimetres. */
typedef struct {
    double rotation[9];
    double translation[3];
} kinect_rigid_transform_t;

typedef struct {
    kinect_camera_calib_t depth;
    kinect_camera_calib_t color;
    kinect_rigid_transform_t depth_to_color;
} kinect_registration_t;

/* Unit rays for every pixel of a depth window, two doubles per pixel: the x and
 * y of the ray where it crosses z = 1. Depends only on the lens, so it is built
 * once and reused for every frame -- unlike the depth-to-colour mapping itself,
 * which shifts with the depth value through parallax and therefore has no
 * frame-independent table.
 *
 * offset_x, offset_y and grid_bin address the window the same way
 * kinect_lens_cos_map does. A pixel outside what the lens model describes is
 * written as (NaN, NaN) rather than failing the call -- (0, 0) is a
 * legitimate ray for a pixel at the optical centre, so it cannot double as
 * the marker. metric_radius plays no part here: it bounds projection into
 * the colour camera, not unprojection of depth pixels.
 *
 * out_capacity counts doubles and must be at least 2 * width * height.
 */
kinect_result_t kinect_registration_build_xy_table(const kinect_camera_calib_t *depth,
                                                   uint32_t offset_x, uint32_t offset_y,
                                                   uint32_t grid_bin,
                                                   uint32_t width, uint32_t height,
                                                   double *out_xy, size_t out_capacity);

/* One depth pixel, at a known distance, expressed as a colour-frame pixel.
 *
 * u, v are calibrated-sensor coordinates on the depth camera's full grid --
 * this unprojects against reg->depth.geometry directly, with no window
 * offset or binning applied. A caller holding a binned or offset depth
 * window (as kinect_registration_build_xy_table addresses it) must convert
 * its window-local indices to full-grid coordinates first; passing window
 * indices as-is compiles and runs, and returns a plausible but wrong answer.
 *
 * Returns KINECT_ERR_ARG for a null pointer or a non-positive depth_mm, and
 * KINECT_ERR_CALIBRATION if the point falls behind the colour camera, outside
 * either lens model, or outside the colour camera's metric_radius when
 * projecting into it.
 */
kinect_result_t kinect_registration_depth_to_color_point(const kinect_registration_t *reg,
                                                         double u, double v,
                                                         double depth_mm,
                                                         double *out_u, double *out_v);

/* Resample a depth frame into the colour camera's frame.
 *
 * Every depth pixel is carried forward into colour space and written to the
 * pixel it lands on; where several land on one, the nearest wins, so a near
 * surface occludes a far one rather than the write order deciding. Colour is
 * much the larger frame, so most output pixels receive nothing and stay 0 --
 * callers must treat 0 as "no measurement", not as "zero millimetres".
 *
 * Each written output pixel holds Z in the COLOUR camera's frame, in
 * millimetres -- not the depth camera's Z that the source pixel carried. This
 * is what a caller unprojecting the pixel with the colour intrinsics needs to
 * recover a 3D point; the two values agree only when the depth-to-colour
 * rotation is the identity. A colour-frame Z that does not fit uint16_t is
 * dropped rather than wrapped, so it never masquerades as a near surface.
 *
 * xy_table is the table built for this depth window by
 * kinect_registration_build_xy_table. xy_table_count counts doubles, the same
 * convention as that function's out_capacity, and must be at least
 * 2 * depth_width * depth_height; a smaller count is rejected with
 * KINECT_ERR_ARG rather than reading past the end of a table built for a
 * smaller window. A depth pixel whose table entry is the NaN marker, or whose
 * ray lands beyond the colour camera's metric_radius when projected,
 * contributes nothing to the output, the same as an unwritten pixel.
 *
 * depth_mm and out_depth_mm must not alias: the output buffer is cleared
 * before the input is read, so an aliased call would zero the input out from
 * under itself.
 */
kinect_result_t kinect_registration_depth_to_color_image(const kinect_registration_t *reg,
                                                         const double *xy_table,
                                                         size_t xy_table_count,
                                                         const uint16_t *depth_mm,
                                                         uint32_t depth_width,
                                                         uint32_t depth_height,
                                                         uint16_t *out_depth_mm,
                                                         uint32_t color_width,
                                                         uint32_t color_height);

#ifdef __cplusplus
}
#endif

#endif /* KINECT_REGISTRATION_H */
