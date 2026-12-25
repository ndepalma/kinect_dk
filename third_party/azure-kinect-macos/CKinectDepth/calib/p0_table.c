#include <math.h>
#include <stdint.h>

#include "blob_internal.h"

/* The polynomial is evaluated in counts of a 16-bit modulus, not in radians.
 *
 * P0_K_SCALE converts a stored coefficient into counts; P0_YN_NORM_CONST
 * centres the row coordinate on zero; P0_FMOD_MODULUS is the wrap; and
 * P0_FINAL_DIVISOR is one count short of the modulus, because the last count is
 * the same phase as the first. Keeping the whole evaluation in counts is what
 * makes the wrap meaningful -- wrapping radians would need a different
 * constant at every step. */
#define P0_YN_NORM_CONST 0.5
#define P0_K_SCALE 9.58738019107841e-05
#define P0_FMOD_MODULUS 65536.0
#define P0_FINAL_DIVISOR 65535.0

/* Spelled out rather than taken from math.h: M_PI is not standard C. */
#define P0_TWO_PI 6.28318530717958647692528676656

kinect_result_t kinect_calib_p0_table(const uint8_t *blob,
                                      size_t blob_len,
                                      int32_t calibration_mode,
                                      uint32_t frequency_index,
                                      kinect_calib_p0_header_t *out_header,
                                      float *out_phase_rad,
                                      size_t out_capacity)
{
    if (!blob || !out_header)
        return KINECT_ERR_ARG;
    if (frequency_index > 2u)
        return KINECT_ERR_ARG;

    /* The only block in the blob whose frequency field counts from one. */
    size_t off = kinect_calib_find_block(blob, blob_len, 0,
                                         (uint8_t)KINECT_CALIB_BLOCK_P0_TABLE,
                                         (int)calibration_mode,
                                         (int)(frequency_index + 1u),
                                         P0_MODE_OFF, P0_FREQ_INDEX_OFF);
    if (off == SIZE_MAX)
        return KINECT_ERR_CALIBRATION;

    uint32_t block_size = kinect_calib_rd_u32(blob + off + CALIB_BLOCK_SIZE_OFF);
    /* find_block only guarantees the block fits in the blob and that the
       mode/freq bytes are in range, not that it is large enough for the fixed
       header this layout reads next -- check before reading the payload. */
    if (block_size < P0_COEFFS_OFF)
        return KINECT_ERR_CALIBRATION;

    uint8_t n_row_coeffs = kinect_calib_rd_u8(blob + off + P0_N_ROWS_COEFFS_OFF);
    uint8_t n_col_coeffs = kinect_calib_rd_u8(blob + off + P0_N_COLS_COEFFS_OFF);
    if (n_row_coeffs != 1u || n_col_coeffs != 3u)
        return KINECT_ERR_UNSUPPORTED;

    uint16_t n_rows = kinect_calib_rd_u16(blob + off + P0_N_ROWS_OFF);
    uint16_t n_cols = kinect_calib_rd_u16(blob + off + P0_N_COLS_OFF);
    if (n_rows == 0u || n_cols == 0u)
        return KINECT_ERR_CALIBRATION;

    /* The dimensions imply the length of the coefficient tail exactly, so
       BlockSize is a second opinion on the same number. Disagreement means one
       of the two is wrong and the tail cannot be trusted. */
    size_t expected_size = (size_t)P0_COEFFS_OFF
                         + 4u * ((size_t)n_rows + 3u * (size_t)n_cols);
    if ((size_t)block_size != expected_size)
        return KINECT_ERR_CALIBRATION;

    out_header->mode = kinect_calib_rd_u8(blob + off + P0_MODE_OFF);
    out_header->frequency_index = (uint8_t)frequency_index;
    out_header->frequency_raw_10khz = kinect_calib_rd_u16(blob + off + P0_FREQ_OFF);
    out_header->n_rows = n_rows;
    out_header->n_cols = n_cols;

    if (!out_phase_rad)
        return KINECT_OK;
    if (out_capacity < (size_t)n_rows * (size_t)n_cols)
        return KINECT_ERR_ARG;

    const uint8_t *row_part = blob + off + P0_COEFFS_OFF;
    const uint8_t *col_part = row_part + (size_t)n_rows * 4u;

    for (uint16_t row = 0; row < n_rows; row++) {
        /* yn is the row's centre expressed on [-0.5, +0.5), so the polynomial
           is symmetric about the middle of the frame. */
        double yn = ((double)row + P0_YN_NORM_CONST) / (double)n_rows
                  - P0_YN_NORM_CONST;
        double yn2 = yn * yn;
        double row_counts =
            (double)kinect_calib_rd_f32(row_part + (size_t)row * 4u) / P0_K_SCALE;

        for (uint16_t col = 0; col < n_cols; col++) {
            const uint8_t *lane = col_part + (size_t)col * 12u;
            double a = (double)kinect_calib_rd_f32(lane + 0);
            double b = (double)kinect_calib_rd_f32(lane + 4);
            double c = (double)kinect_calib_rd_f32(lane + 8);

            double counts = fmod(row_counts + (a * yn2 + b * yn + c) / P0_K_SCALE,
                                 P0_FMOD_MODULUS);
            /* fmod keeps the sign of its left operand, and a phase offset below
               zero is the same angle one turn up. */
            if (counts < 0.0)
                counts += P0_FMOD_MODULUS;

            uint32_t whole = (uint32_t)llround(counts) & 0xffffu;
            out_phase_rad[(size_t)row * (size_t)n_cols + (size_t)col] =
                (float)((double)whole * P0_TWO_PI / P0_FINAL_DIVISOR);
        }
    }

    return KINECT_OK;
}
