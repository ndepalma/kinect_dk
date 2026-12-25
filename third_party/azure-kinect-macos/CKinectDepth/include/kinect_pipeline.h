/* kinect_pipeline.h -- the depth pipeline as one object.
 *
 * The stage functions in kinect_stages.h are stateless and take caller-owned
 * buffers, which is what makes them testable. This header is the assembly: it
 * decodes the calibration once, owns the scratch, and runs the stages in order
 * for each raw frame.
 *
 * All allocation happens in kinect_depth_create. kinect_depth_process never
 * allocates, so a caller running at frame rate has no allocator in its loop.
 */
#ifndef KINECT_PIPELINE_H
#define KINECT_PIPELINE_H

#include <stdbool.h>

#include "kinect_depth.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    /* Pick the fastest backend this build supports. */
    KINECT_BACKEND_AUTO = 0,
    KINECT_BACKEND_CPU = 1,
    KINECT_BACKEND_METAL = 2
} kinect_backend_t;

typedef struct {
    /* Joint bilateral smoothing of the phase field before unwrapping. On by
       default: without it, noise flips the wrap decision and costs a whole
       ambiguity interval. */
    bool enable_filter;
    /* Zero the depth at pixels the filter judged to straddle an edge. Requires
       enable_filter; ignored without it. */
    bool enable_edge_mask;
    kinect_backend_t backend;
} kinect_depth_options_t;

/* enable_filter and enable_edge_mask true, backend KINECT_BACKEND_AUTO. */
kinect_depth_options_t kinect_depth_default_options(void);

typedef struct kinect_depth kinect_depth_t;

/* Build an engine for one mode from one calibration blob.
 *
 * calibration may be NULL only for KINECT_MODE_PASSIVE_IR, which has no
 * per-mode calibration and needs no lens map. options may be NULL, meaning
 * kinect_depth_default_options().
 *
 * Returns KINECT_ERR_ARG for a null out_depth, an unknown mode, or a missing
 * blob; KINECT_ERR_UNSUPPORTED for a backend this build does not have;
 * KINECT_ERR_MEMORY if allocation fails; and KINECT_ERR_CALIBRATION if the blob
 * is malformed or describes a different geometry than the mode does -- a grid
 * that is not the mode's output grid, a modulation frequency that is not the
 * device's, window offsets that disagree between frequencies, or a frequency
 * missing one of its three temperature captures.
 *
 * *out_depth is set only on success.
 */
kinect_result_t kinect_depth_create(const uint8_t *calibration,
                                    size_t cal_len,
                                    kinect_depth_mode_t mode,
                                    const kinect_depth_options_t *options,
                                    kinect_depth_t **out_depth);

/* Releases the engine. NULL is a no-op. */
void kinect_depth_destroy(kinect_depth_t *engine);

/* Pixels in each output plane. 0 for a null engine. */
size_t kinect_depth_pixel_count(const kinect_depth_t *engine);

/* Turn one raw frame into depth and amplitude.
 *
 * out_depth_mm receives depth along the optical axis in millimetres, 0 where
 * the pixel has no usable measurement. out_amplitude receives active-brightness
 * counts. Either may be NULL to skip it, but not both. Both planes hold
 * kinect_depth_pixel_count(engine) entries, and out_capacity must be at least
 * that.
 *
 * For KINECT_MODE_PASSIVE_IR out_depth_mm must be NULL: the mode measures no
 * depth, and filling it with zeros would be indistinguishable from a scene of
 * unusable pixels.
 *
 * raw_len may exceed the mode's frame size -- a USB bulk read rounded up to a
 * transfer-size multiple is accepted unchanged.
 *
 * Returns KINECT_ERR_ARG for a null engine, a null raw pointer, both outputs
 * null, insufficient out_capacity, or a depth buffer on PASSIVE_IR;
 * KINECT_ERR_FRAME for a short or malformed frame.
 */
kinect_result_t kinect_depth_process(kinect_depth_t *engine,
                                     const uint8_t *raw,
                                     size_t raw_len,
                                     uint16_t *out_depth_mm,
                                     uint16_t *out_amplitude,
                                     size_t out_capacity);

#ifdef __cplusplus
}
#endif

#endif /* KINECT_PIPELINE_H */
