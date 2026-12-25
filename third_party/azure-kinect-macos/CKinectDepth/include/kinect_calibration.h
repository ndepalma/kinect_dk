/* kinect_calibration.h -- the Kinect DK's factory calibration blob.
 *
 * The blob is a 16-byte file header followed by a chain of self-sizing blocks.
 * Every field offset in the implementation is stated relative to the block
 * start, so it includes the block's 24-byte info record.
 */
#ifndef KINECT_CALIBRATION_H
#define KINECT_CALIBRATION_H

#include "kinect_depth.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    KINECT_CALIB_BLOCK_GEOMETRIC = 71,
    KINECT_CALIB_BLOCK_P0_TABLE = 80,
    KINECT_CALIB_BLOCK_SPATIAL_TEMP = 83,
    KINECT_CALIB_BLOCK_GLOBAL_TEMP = 84
} kinect_calib_block_id_t;

/* At most three captures share one (mode, frequency) temperature key. */
#define KINECT_CALIB_MAX_TEMP_CAPTURES 3

/* Pinhole intrinsics plus Brown-Conrady distortion, on the calibration grid
   given by calib_width x calib_height. A mode whose grid_bin is 2 addresses
   this grid at half resolution. */
typedef struct {
    float fx;
    float fy;
    float cx;
    float cy;
    float codx;      /* centre of distortion, x */
    float cody;      /* centre of distortion, y */
    float k[6];      /* radial distortion */
    float p1;        /* tangential distortion */
    float p2;
    uint16_t calib_width;
    uint16_t calib_height;
} kinect_calib_geometry_t;

/* Read the single GEOMETRIC block, which covers every mode.
 *
 * Returns KINECT_ERR_ARG for a null pointer, KINECT_ERR_UNSUPPORTED if the
 * block is a version this layout does not describe, and KINECT_ERR_CALIBRATION
 * if the block is absent, its declared size is not the one this version has,
 * the blob is malformed, or the intrinsics are implausible.
 *
 * Only the version earns KINECT_ERR_UNSUPPORTED: it names a format this reader
 * could be taught. A wrong size at a known version is a malformed block, which
 * is what the global, spatial and P0 readers call their equivalent case.
 *
 * The implausible-intrinsics case is the one KINECT_ERR_CALIBRATION return
 * that happens after parsing, so *out_geometry has already been fully
 * populated from the block by the time it is returned. Every other error
 * path -- the null-pointer KINECT_ERR_ARG, KINECT_ERR_UNSUPPORTED, and the
 * absent-block and wrong-size KINECT_ERR_CALIBRATION -- leaves *out_geometry
 * untouched. */
kinect_result_t kinect_calib_geometry(const uint8_t *blob,
                                      size_t blob_len,
                                      kinect_calib_geometry_t *out_geometry);

/* Whole-frame temperature correction: two polynomials in the frame's sensor and
   laser temperatures, one for amplitude and one for phase. */
typedef struct {
    uint8_t mode;
    uint8_t frequency_index;
    uint8_t capture_num;
    float amplitude_coeff[8];
    float phase_coeff[8];
} kinect_calib_global_temp_t;

/* Collect every GLOBAL_TEMP_CORRECTION block for one (mode, frequency), sorted
 * ascending by capture_num -- the chain order is not guaranteed.
 *
 * calibration_mode is the mode-info field of the same name, not the enum.
 *
 * Returns KINECT_ERR_ARG for a null pointer or an out_capacity below the number
 * of matching blocks, and KINECT_ERR_CALIBRATION if no block matches. */
kinect_result_t kinect_calib_global_temp(const uint8_t *blob,
                                         size_t blob_len,
                                         int32_t calibration_mode,
                                         uint32_t frequency_index,
                                         kinect_calib_global_temp_t *out_blocks,
                                         size_t out_capacity,
                                         size_t *out_count);

/* Per-row and per-column temperature correction. row_temp_coeff uses entries
   [1] and [3]; column_temp_coeff uses entries [5..9] as a quartic in c0..c4.
   The remaining entries are present on disk but unused. */
typedef struct {
    uint8_t mode;
    uint8_t frequency_index;
    uint16_t frequency_raw_10khz;
    uint16_t n_rows;
    uint16_t n_cols;
    uint16_t offset_rows;
    uint16_t offset_cols;
    float row_temp_coeff[4];
    float column_temp_coeff[10];
    float base_cal_temperature[3];
} kinect_calib_spatial_temp_t;

/* Read the SPATIAL_TEMP_CORRECTION block for one (mode, frequency).
 *
 * Pass NULL for out_column_offsets to read the header alone; n_cols then tells
 * the caller how large a table to supply on a second call. Otherwise
 * out_capacity must be at least n_cols.
 *
 * Returns KINECT_ERR_ARG for a null pointer or an out_capacity below n_cols,
 * and KINECT_ERR_CALIBRATION if the block is absent or its declared size
 * disagrees with n_cols.
 *
 * The out_capacity-below-n_cols case is the one error path that happens after
 * *out_header is populated, which is why a caller may read n_cols from it and
 * retry with the right capacity; out_column_offsets itself is left untouched.
 * Every other error path -- including the null-pointer KINECT_ERR_ARG --
 * leaves *out_header untouched too. */
kinect_result_t kinect_calib_spatial_temp(const uint8_t *blob,
                                          size_t blob_len,
                                          int32_t calibration_mode,
                                          uint32_t frequency_index,
                                          kinect_calib_spatial_temp_t *out_header,
                                          int16_t *out_column_offsets,
                                          size_t out_capacity);

/* The P0 phase table's dimensions and the block it came from. n_rows and n_cols
   are the table's own grid. On every device observed it equals the mode's
   output grid, and kinect_depth_create refuses a blob where it does not --
   resampling a phase table would invent measurements. */
typedef struct {
    uint8_t mode;
    uint8_t frequency_index;      /* 0-based, normalised from the 1-based field on disk */
    uint16_t frequency_raw_10khz;
    uint16_t n_rows;
    uint16_t n_cols;
} kinect_calib_p0_header_t;

/* Expand the P0_TABLE block for one (mode, frequency) into per-pixel phase
 * offsets in radians, row-major, n_rows * n_cols entries.
 *
 * calibration_mode is the mode-info field of the same name, not the enum.
 * frequency_index is 0-based, matching every other function here; the 1-based
 * field this block uses on disk is an implementation detail.
 *
 * Pass NULL for out_phase_rad to read the header alone; n_rows and n_cols then
 * tell the caller how large a table to supply on a second call. Otherwise
 * out_capacity must be at least n_rows * n_cols.
 *
 * Returns KINECT_ERR_ARG for a null pointer, a frequency_index above 2, or an
 * out_capacity below n_rows * n_cols; KINECT_ERR_UNSUPPORTED if the block
 * declares a coefficient shape other than one row coefficient and three column
 * coefficients; and KINECT_ERR_CALIBRATION if the block is absent or its
 * declared size disagrees with its dimensions. */
kinect_result_t kinect_calib_p0_table(const uint8_t *blob,
                                      size_t blob_len,
                                      int32_t calibration_mode,
                                      uint32_t frequency_index,
                                      kinect_calib_p0_header_t *out_header,
                                      float *out_phase_rad,
                                      size_t out_capacity);

#ifdef __cplusplus
}
#endif

#endif /* KINECT_CALIBRATION_H */
