/* kinect_stages.h -- the depth pipeline's individual stages.
 *
 * Each stage is a pure function over caller-owned buffers: no allocation, no
 * hidden state, no global configuration. This is deliberate. It makes each
 * stage testable in isolation, and it is the contract the Metal backend
 * implements so that a GPU stage can be swapped in one at a time and checked
 * against its CPU twin.
 *
 * Most callers want kinect_pipeline.h instead; this header is for people
 * building something the pipeline does not do.
 */
#ifndef KINECT_STAGES_H
#define KINECT_STAGES_H

#include "kinect_depth.h"
#include "kinect_wire.h"
#include "kinect_calibration.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------- demodulate
 *
 * The sensor reports three taps per modulation frequency: three correlations of
 * the returned light against reference waveforms 120 degrees apart. Recovering
 * the complex measurement (R, I) from them is an overdetermined least-squares
 * problem, and the basis below is the (renormalised) pseudo-inverse that solves
 * it.
 */

/* The GLOBAL_TEMP polynomial's coefficients are expressed against temperature
 * divided by 100, not against degrees Celsius directly. Frame temperatures
 * arrive from the wire already in Celsius (kinect_frame_temps_t), so the scale
 * is applied here rather than being folded invisibly into the inputs.
 */
#define KINECT_TEMP_POLY_SCALE 0.01

/* Row-major 2x3 matrix mapping three taps onto (R, I):
 *   R = r[0]*tap0 + r[1]*tap1 + r[2]*tap2
 *   I = i[0]*tap0 + i[1]*tap1 + i[2]*tap2
 */
typedef struct {
    double r[3];
    double i[3];
} kinect_demod_basis_t;

/* Evaluate one GLOBAL_TEMP polynomial at this frame's temperatures.
 *
 * Eight coefficients: constant, sensor linear, laser0 linear, laser1 linear,
 * laser0 square, laser1 square, laser0 cube, laser1 cube. Used for both the
 * per-tap gain (amplitude_coeff) and the per-tap phase offset (phase_coeff).
 *
 * Returns 0.0 if either argument is NULL.
 */
double kinect_temp_poly(const float coeffs[8], const kinect_frame_temps_t *temps);

/* Build the demodulation basis for one modulation frequency.
 *
 * cap_gain[t] and cap_phase_off[t] are this frame's calibrated gain and phase
 * offset for tap t, normally from kinect_temp_poly. binning_shift cancels the
 * gain that host-side binning introduced by summing rather than averaging:
 * pass kinect_depth_mode_info()->host_bin == 2 ? 2 : 0.
 *
 * The result is normalised so that the recovered magnitude does not depend on
 * the calibrated gains. That scaling cannot affect the recovered phase.
 *
 * Returns KINECT_ERR_ARG for a null pointer, and KINECT_ERR_CALIBRATION if the
 * gains and offsets do not span the plane (the normal equations are singular),
 * which means the calibration is not usable.
 */
kinect_result_t kinect_demod_basis(const double cap_gain[3],
                                   const double cap_phase_off[3],
                                   uint32_t binning_shift,
                                   kinect_demod_basis_t *out_basis);

/* Project three tap planes onto (R, I), pixel by pixel.
 *
 * All five buffers hold count elements. out_r and out_i must not overlap each
 * other; they may not alias the tap planes either.
 *
 * Returns KINECT_ERR_ARG for a null pointer or count == 0.
 */
kinect_result_t kinect_stage_demodulate(const kinect_demod_basis_t *basis,
                                        const int32_t *tap0,
                                        const int32_t *tap1,
                                        const int32_t *tap2,
                                        size_t count,
                                        double *out_r,
                                        double *out_i);

/* ----------------------------------------------------------------- calibrate
 *
 * Every pixel carries its own phase offset: the illuminator does not reach the
 * whole field of view at the same instant, and the sensor's readout adds a
 * column-dependent skew that grows with temperature. The static part lives in
 * the per-pixel P0 table; the temperature-dependent part is a small polynomial
 * in (row, column). Both combine into one angle applied as a rotation of the
 * complex measurement -- necessarily before atan2, since after atan2 it would
 * no longer be a rotation.
 */

/* The SPATIAL_TEMP coefficients are expressed against temperature divided by
 * 100, matching KINECT_TEMP_POLY_SCALE. Frame temperatures are in Celsius.
 */
#define KINECT_SPATIAL_TEMP_SCALE 0.01

/* The total phase correction for one pixel, in radians.
 *
 * p0_phase_rad is that pixel's entry in the P0 table. row and col are indices
 * into the spatial block's own grid. When sensor_temp_c equals the block's
 * calibration temperature the polynomial contributes exactly nothing and the
 * result is p0_phase_rad unchanged.
 *
 * Returns 0.0 if spatial is NULL, or if its n_rows or n_cols is zero.
 */
double kinect_spatial_theta(const kinect_calib_spatial_temp_t *spatial,
                            double sensor_temp_c,
                            double p0_phase_rad,
                            uint32_t row,
                            uint32_t col);

/* Rotate the complex value (*r, *i) by theta radians, in place. */
void kinect_complex_rotate(double *r, double *i, double theta);

/* Apply the spatial correction across a frame and read out polar coordinates.
 *
 * All six buffers hold width * height elements; p0_phase_rad is the decoded P0
 * table for this frequency. out_phase_rad lands in [0, 2*pi). out_amplitude is
 * the magnitude, which the rotation leaves untouched.
 *
 * The spatial block's grid must match width and height exactly; a mismatch is
 * KINECT_ERR_ARG here because the caller paired the wrong two things. (The
 * pipeline checks the same relationship against the mode at create time and
 * reports KINECT_ERR_CALIBRATION, because there the blob is what is wrong.)
 *
 * Returns KINECT_ERR_ARG for a null pointer, a zero dimension, or a grid
 * mismatch.
 */
kinect_result_t kinect_stage_calibrate(const kinect_calib_spatial_temp_t *spatial,
                                       const float *p0_phase_rad,
                                       double sensor_temp_c,
                                       uint32_t width,
                                       uint32_t height,
                                       const double *in_r,
                                       const double *in_i,
                                       double *out_phase_rad,
                                       double *out_amplitude);

/* -------------------------------------------------------------------- filter
 *
 * Smooth the phase field before unwrapping. This ordering is load-bearing:
 * unwrapping picks a whole number of cycles per pixel, and at 198 MHz one cycle
 * is 757 mm, so a pixel nudged across a cycle boundary by noise lands most of a
 * metre from its neighbours. Filtering first is what keeps the wrong-wrap rate
 * under one percent.
 *
 * Phase cannot be averaged directly -- 0.01 and 6.27 rad are neighbours on the
 * circle but their mean is pi. So the filter averages unit vectors, weighting
 * each neighbour by spatial distance and by how well its phase agrees with the
 * centre. Disagreeing neighbours are suppressed, which preserves real depth
 * discontinuities instead of smearing across them.
 */

/* Amplitude-to-confidence scale. The device's confidence thresholds are
 * expressed against a scaled amplitude; this is that scale.
 */
#define KINECT_AB_SCALE 1.9248

/* Largest window the stage will accept, so the spatial kernel can live on the
 * stack and the hot loop needs no allocation.
 */
#define KINECT_FILTER_MAX_WINDOW 9

typedef struct {
    uint32_t window;          /* odd, <= KINECT_FILTER_MAX_WINDOW */
    double   gaussian_sigma;  /* spatial kernel width, in pixels */
    double   exp_term;        /* how sharply disagreeing neighbours are suppressed */
    double   edge_threshold;  /* inner-ring agreement below which a pixel is an edge */
    double   low_ab;          /* scaled-amplitude confidence floor */
    double   ab_scale;        /* normally KINECT_AB_SCALE */
} kinect_filter_params_t;

/* The device's filter parameters for one depth mode.
 *
 * Returns KINECT_ERR_ARG for a null pointer or for KINECT_MODE_PASSIVE_IR,
 * which carries no phase and is never filtered.
 */
kinect_result_t kinect_filter_default_params(kinect_depth_mode_t mode,
                                             kinect_filter_params_t *out);

/* Number of doubles kinect_stage_filter needs as scratch for this frame size. */
size_t kinect_stage_filter_scratch_count(uint32_t width, uint32_t height);

/* Filter one frequency's phase field.
 *
 * out_phase_rad lands in [0, 2*pi) and MAY alias phase_rad: the stage reads the
 * whole field into scratch before writing anything.
 *
 * inout_invalid, if not NULL, is a width*height edge mask that the stage only
 * ever sets bits in -- never clears. Passing the same mask to each frequency in
 * turn accumulates the union of their edges, which is what the pipeline wants:
 * a pixel straddling a depth step is unusable no matter which frequency saw it.
 *
 * scratch must hold at least kinect_stage_filter_scratch_count() doubles. The
 * stage allocates nothing.
 *
 * Returns KINECT_ERR_ARG for a null pointer, a zero dimension, an even or
 * oversized window, or insufficient scratch.
 */
kinect_result_t kinect_stage_filter(const kinect_filter_params_t *params,
                                    const double *phase_rad,
                                    const double *amplitude,
                                    uint32_t width,
                                    uint32_t height,
                                    double *out_phase_rad,
                                    uint8_t *inout_invalid,
                                    double *scratch,
                                    size_t scratch_count);

/* -------------------------------------------------------------------- unwrap
 *
 * One modulation frequency measures phase, not distance: at 198 MHz the reading
 * repeats every 757 mm, so a target at 800 mm looks exactly like one at 1557
 * mm. The sensor measures at three frequencies at once, each with its own
 * ladder of candidate distances, and the true distance is where the three
 * ladders agree.
 */

/* Speed of light in air, in metres per second. The device's calibration is
 * expressed against this value; the vacuum figure would shift every distance by
 * about 30 parts per million.
 */
#define KINECT_SPEED_OF_LIGHT_IN_AIR 299714112.0

/* The distance at which this modulation frequency's phase reading repeats.
 *
 * freq_raw_10khz is the frequency in units of 10 kHz, as the calibration stores
 * it (19800 means 198 MHz). Returns 0.0 for a zero frequency.
 */
double kinect_unambiguous_range_mm(uint32_t freq_raw_10khz);

/* How many wrap counts of the coarsest frequency the search must try.
 *
 * The three ladders realign after the coarse frequency divided by the greatest
 * common divisor of all three. Deriving this rather than hard-coding it keeps
 * the search correct if the frequency set ever changes.
 *
 * Returns 0 for a null pointer or a degenerate frequency set.
 */
uint32_t kinect_wrap_search_count(const uint32_t freq_raw_10khz[3]);

/* Combine three wrapped phase fields into one radial distance field.
 *
 * phase0/1/2 hold count elements each, in [0, 2*pi), matching the frequency
 * order in freq_raw_10khz. out_radial_mm receives the distance along each
 * pixel's line of sight -- not depth along the optical axis; that is what the
 * projection stage produces.
 *
 * Inconsistent phases (a noisy or unlit pixel) still produce a finite answer
 * inside the searched span; deciding such a pixel is unusable is the caller's
 * job, via the filter's edge mask and an amplitude threshold.
 *
 * Returns KINECT_ERR_ARG for a null pointer, count == 0, or a zero frequency.
 */
kinect_result_t kinect_stage_unwrap(const double *phase0,
                                    const double *phase1,
                                    const double *phase2,
                                    const uint32_t freq_raw_10khz[3],
                                    size_t count,
                                    double *out_radial_mm);

/* ---------------------------------------------------------------------- lens
 *
 * Unwrapping produces distance along each pixel's line of sight. Consumers want
 * depth along the optical axis, so that a flat wall reads flat. Converting
 * between them needs the angle each pixel's ray makes with the axis, which
 * needs the lens model inverted.
 *
 * The forward model (ray -> pixel) is Brown-Conrady with a rational radial
 * term. The inverse has no closed form and is solved by fixed-point iteration,
 * guarded by a branch limit past which the rational term stops being monotonic
 * and by a re-projection check.
 */

#define KINECT_UNPROJECT_MAX_ITERS         150
#define KINECT_UNPROJECT_TOLERANCE         1e-10
#define KINECT_UNPROJECT_FORWARD_TOLERANCE 1e-7

/* Project a normalised ray direction (x, y) = (X/Z, Y/Z) to a pixel.
 *
 * Returns KINECT_ERR_ARG for a null pointer, and KINECT_ERR_CALIBRATION if the
 * radial denominator vanishes at this radius.
 */
kinect_result_t kinect_lens_project(const kinect_calib_geometry_t *g,
                                    double x, double y,
                                    double *out_u, double *out_v);

/* The squared radius past which the radial term stops being a usable function:
 * the first zero of either cubic, or 400.0 if neither crosses inside the
 * modelled range. Returns 0.0 for a null pointer.
 */
double kinect_lens_branch_limit_r2(const kinect_calib_geometry_t *g);

/* Recover the normalised ray direction that projects to pixel (u, v).
 *
 * Returns KINECT_ERR_ARG for a null pointer, and KINECT_ERR_CALIBRATION if the
 * iteration does not converge or its answer does not re-project onto the pixel
 * it came from -- both mean this pixel lies outside what the lens model
 * describes, not that the calibration is corrupt.
 */
kinect_result_t kinect_lens_unproject(const kinect_calib_geometry_t *g,
                                      double u, double v,
                                      double *out_x, double *out_y);

/* Same as kinect_lens_unproject, but the caller supplies limit_r2 -- normally
 * from kinect_lens_branch_limit_r2 -- instead of it being recomputed inside.
 * The limit depends only on the lens coefficients, never on the pixel, so a
 * caller sweeping a whole frame (kinect_lens_cos_map's own use, and the
 * pattern to follow) scans for it once instead of once per pixel.
 *
 * Same return values as kinect_lens_unproject.
 */
kinect_result_t kinect_lens_unproject_with_limit(const kinect_calib_geometry_t *g,
                                                 double u, double v,
                                                 double limit_r2,
                                                 double *out_x, double *out_y);

/* Build the per-pixel cos(alpha) map for one depth window.
 *
 * The depth window is a sub-rectangle of the calibrated sensor, possibly with
 * 2x2 grid binning; offset_x/offset_y are its origin in calibrated sensor
 * pixels and grid_bin is 1 or 2. Pixels the lens model cannot describe get 0.0
 * rather than an error, so one bad corner does not fail a whole calibration.
 *
 * Returns KINECT_ERR_ARG for a null pointer, a zero dimension or bin, or
 * insufficient out_capacity; KINECT_ERR_CALIBRATION if the window does not fit
 * inside the calibrated sensor.
 */
kinect_result_t kinect_lens_cos_map(const kinect_calib_geometry_t *g,
                                    uint32_t offset_x, uint32_t offset_y,
                                    uint32_t grid_bin,
                                    uint32_t width, uint32_t height,
                                    double *out_cos, size_t out_capacity);

/* Turn radial distance into depth along the optical axis.
 *
 * out_z_mm may alias radial_mm. Pixels with cos_alpha <= 0 get 0.0.
 *
 * Returns KINECT_ERR_ARG for a null pointer or count == 0.
 */
kinect_result_t kinect_stage_project(const double *radial_mm,
                                     const double *cos_alpha,
                                     size_t count,
                                     double *out_z_mm);

#ifdef __cplusplus
}
#endif

#endif /* KINECT_STAGES_H */
