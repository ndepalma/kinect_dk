/* kinect_wire.h -- the Kinect DK depth sensor's raw USB frame formats.
 *
 * This is a low-level but stable API: the wire format is one of this project's
 * deliverables, and a caller that only wants decoded taps can use it directly
 * without the rest of the pipeline.
 */
#ifndef KINECT_WIRE_H
#define KINECT_WIRE_H

#include "kinect_depth.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Decode an E12BitSigmaStar plane body (the plane's bytes after its header).
 *
 * Five 12-bit codes per eight bytes; each code is an 11-bit sign/exponent/
 * mantissa compact float. body_len must be a multiple of 8.
 *
 * out_samples receives body_len / 8 * 5 signed samples. out_saturated, if not
 * NULL, receives 1 for each sample that carried the sensor's saturation
 * sentinel and 0 otherwise; a saturated sample's value is 0 and must not be
 * used. out_count receives the number of samples written.
 *
 * Returns KINECT_ERR_ARG for a null pointer or insufficient out_capacity, and
 * KINECT_ERR_FRAME if body_len is not a multiple of 8. On any error nothing is
 * written to the output buffers.
 */
kinect_result_t kinect_wire_decode_e12(const uint8_t *body,
                                       size_t body_len,
                                       int32_t *out_samples,
                                       uint8_t *out_saturated,
                                       size_t out_capacity,
                                       size_t *out_count);

/* Decode an E8BitCompressed plane body (WFOV_UNBINNED only).
 *
 * One byte per sample, each an 8-bit sign/exponent/mantissa compact float
 * holding a *vertical DPCM residual*: the difference against the reconstructed
 * sample one row above. Row 0 is the unpredicted seed. body_len must be a whole
 * number of rows of `width` samples.
 *
 * out_saturated, if not NULL, receives 1 where the byte carried the saturation
 * sentinel. A saturated byte contributes a residual of 0, and the flag applies
 * only to that sample -- the column sum continues through it.
 *
 * Returns KINECT_ERR_ARG for a null pointer, a zero width, or insufficient
 * out_capacity, and KINECT_ERR_FRAME if body_len is not a multiple of width. On
 * any error nothing is written to the output buffers.
 */
kinect_result_t kinect_wire_decode_e8_dpcm(const uint8_t *body,
                                           size_t body_len,
                                           uint32_t width,
                                           int32_t *out_samples,
                                           uint8_t *out_saturated,
                                           size_t out_capacity,
                                           size_t *out_count);

/* Locate one plane's body inside a raw frame.
 *
 * Planes are ordered plane_index = frequency_index * 3 + tap, each a fixed
 * header (KINECT_E12_PLANE_HEADER_BYTES or KINECT_E8_PLANE_HEADER_BYTES,
 * uninterpreted here) followed by its body.
 *
 * Positions derive entirely from the mode's declared raw_frame_bytes. raw_len
 * is consulted only to reject a short buffer, so a buffer padded by a USB bulk
 * transfer rounding up to a transfer-size multiple yields exactly the same
 * pointers as an exact-length one.
 *
 * out_body receives a pointer into `raw`, valid as long as `raw` is.
 *
 * Returns KINECT_ERR_ARG for a null pointer, an unknown mode, or a plane index
 * beyond the mode's plane_count, and KINECT_ERR_FRAME if raw_len is shorter
 * than the mode's raw_frame_bytes.
 */
kinect_result_t kinect_frame_plane(kinect_depth_mode_t mode,
                                   const uint8_t *raw,
                                   size_t raw_len,
                                   uint32_t frequency_index,
                                   uint32_t tap,
                                   const uint8_t **out_body,
                                   size_t *out_body_len);

/* Temperatures in degrees Celsius, read from the frame footer. They drive the
   calibration temperature model, which is why they travel with the frame. */
typedef struct {
    double sensor_temp_c;
    double laser_temp0_c;
    double laser_temp1_c;
} kinect_frame_temps_t;

/* Read the frame's trailing 40-byte footer.
 *
 * The footer must begin with the ASCII magic "MRMF". A footer that does not is
 * reported as KINECT_ERR_FRAME rather than decoded: a missing magic means the
 * buffer is misaligned, and any temperature read from it would poison every
 * downstream correction.
 *
 * Returns KINECT_ERR_ARG for a null pointer or unknown mode, KINECT_ERR_FRAME
 * for a short buffer or a bad magic.
 */
kinect_result_t kinect_frame_temps(kinect_depth_mode_t mode,
                                   const uint8_t *raw,
                                   size_t raw_len,
                                   kinect_frame_temps_t *out_temps);

/* Reduce a decoded sample plane by summing each 2x2 block (NFOV_2X2BINNED).
 *
 * Summing, not averaging: the taps stay in the integer domain, and the
 * factor-of-four gain is removed later by the demodulation basis, which divides
 * by 2^digital_binning_shift. Averaging here would double-correct.
 *
 * width and height must both be even. The output grid is width/2 by height/2.
 * out_samples may alias in_samples: a block's output index is always lower than
 * the last input index that block reads, so a forward scan is safe. The same
 * holds for out_saturated and in_saturated.
 *
 * A binned sample is flagged saturated when any of its four contributors was.
 * Pass NULL for both saturation buffers to skip flag handling; passing
 * out_saturated without in_saturated is KINECT_ERR_ARG.
 *
 * Returns KINECT_ERR_ARG for a null pointer, an odd or zero dimension, or
 * insufficient out_capacity. On error nothing is written.
 */
kinect_result_t kinect_wire_bin_2x2(const int32_t *in_samples,
                                    const uint8_t *in_saturated,
                                    uint32_t width,
                                    uint32_t height,
                                    int32_t *out_samples,
                                    uint8_t *out_saturated,
                                    size_t out_capacity);

#ifdef __cplusplus
}
#endif

#endif /* KINECT_WIRE_H */
