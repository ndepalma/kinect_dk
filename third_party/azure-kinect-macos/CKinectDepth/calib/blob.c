#include <stdint.h>
#include <string.h>

#include "blob_internal.h"

uint8_t kinect_calib_rd_u8(const uint8_t *p) { return p[0]; }

uint16_t kinect_calib_rd_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

uint32_t kinect_calib_rd_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

int16_t kinect_calib_rd_i16(const uint8_t *p)
{
    return (int16_t)kinect_calib_rd_u16(p);
}

float kinect_calib_rd_f32(const uint8_t *p)
{
    uint32_t bits = kinect_calib_rd_u32(p);
    float value;
    memcpy(&value, &bits, sizeof value);
    return value;
}

size_t kinect_calib_chain_start(const uint8_t *blob, size_t blob_len)
{
    if (blob_len < CALIB_FILE_HEADER_BYTES)
        return SIZE_MAX;
    return (size_t)kinect_calib_rd_u8(blob + CALIB_CHAIN_START_OFF);
}

size_t kinect_calib_find_block(const uint8_t *blob, size_t blob_len, size_t from_off,
                               uint8_t want_id, int mode, int freq_index,
                               int mode_off, int freq_off)
{
    size_t off = from_off;
    if (off == 0)
    {
        off = kinect_calib_chain_start(blob, blob_len);
        if (off == SIZE_MAX)
            return SIZE_MAX;
    }

    while (off + CALIB_BLOCK_INFO_BYTES <= blob_len)
    {
        uint8_t block_id = kinect_calib_rd_u8(blob + off + CALIB_BLOCK_ID_OFF);
        uint32_t block_size = kinect_calib_rd_u32(blob + off + CALIB_BLOCK_SIZE_OFF);
        /* A zero size would not advance, and a size past the end cannot be
           trusted to describe the next block either -- stop rather than walk
           into whatever follows. */
        if (block_size == 0 || off + (size_t)block_size > blob_len)
            return SIZE_MAX;

        if (block_id == want_id)
        {
            if (mode_off < 0)
                return off;
            /* Bound whichever of the two key bytes sits further from the block
               start -- every call site today happens to pass mode_off below
               freq_off, but nothing enforces that, and this must stay correct
               if it ever changes. */
            if ((size_t)(off + (size_t)(mode_off > freq_off ? mode_off : freq_off)) < blob_len &&
                kinect_calib_rd_u8(blob + off + mode_off) == (uint8_t)mode &&
                kinect_calib_rd_u8(blob + off + freq_off) == (uint8_t)freq_index)
                return off;
        }
        off += block_size;
    }
    return SIZE_MAX;
}

kinect_result_t kinect_calib_geometry(const uint8_t *blob,
                                      size_t blob_len,
                                      kinect_calib_geometry_t *out_geometry)
{
    if (!blob || !out_geometry)
        return KINECT_ERR_ARG;

    size_t off = kinect_calib_find_block(blob, blob_len, 0,
                                         (uint8_t)KINECT_CALIB_BLOCK_GEOMETRIC,
                                         0, 0, -1, -1);
    if (off == SIZE_MAX)
        return KINECT_ERR_CALIBRATION;

    uint8_t version = kinect_calib_rd_u8(blob + off + CALIB_BLOCK_VERSION_OFF);
    uint32_t block_size = kinect_calib_rd_u32(blob + off + CALIB_BLOCK_SIZE_OFF);
    /* Refuse rather than guess. A later version carries an extra skew field,
       shifting every parameter after it -- parsed with this layout it would
       swap focal length for principal point and still produce a plausible
       depth image. */
    if (version != GEOM_BLOCK_VERSION)
        return KINECT_ERR_UNSUPPORTED;
    /* A size this layout does not describe is a malformed block, not a newer
       format this reader could be taught: the version already said it is this
       format. Same reasoning, and same error code, as the size checks in the
       global, spatial and P0 readers below. */
    if (block_size != GEOM_BLOCK_BYTES)
        return KINECT_ERR_CALIBRATION;

    const uint8_t *p = blob + off + GEOM_PARAMS_OFF;
    memset(out_geometry, 0, sizeof *out_geometry);
    out_geometry->calib_width = kinect_calib_rd_u16(blob + off + GEOM_CALIB_WIDTH_OFF);
    out_geometry->calib_height = kinect_calib_rd_u16(blob + off + GEOM_CALIB_HEIGHT_OFF);
    out_geometry->fx = kinect_calib_rd_f32(p + 0);
    out_geometry->fy = kinect_calib_rd_f32(p + 4);
    out_geometry->cx = kinect_calib_rd_f32(p + 8);
    out_geometry->cy = kinect_calib_rd_f32(p + 12);
    out_geometry->codx = kinect_calib_rd_f32(p + 16);
    out_geometry->cody = kinect_calib_rd_f32(p + 20);
    for (int i = 0; i < 6; i++)
        out_geometry->k[i] = kinect_calib_rd_f32(p + 24 + i * 4);
    out_geometry->p1 = kinect_calib_rd_f32(p + 48);
    out_geometry->p2 = kinect_calib_rd_f32(p + 52);

    /* A focal length at or below 1 pixel, or an empty grid, means the fields
       were not what this layout says they are. */
    if (!(out_geometry->fx > 1.0f) || !(out_geometry->fy > 1.0f) ||
        out_geometry->calib_width == 0 || out_geometry->calib_height == 0)
        return KINECT_ERR_CALIBRATION;

    return KINECT_OK;
}

static void read_global_temp(const uint8_t *blob, size_t off, kinect_calib_global_temp_t *out)
{
    memset(out, 0, sizeof *out);
    out->mode = kinect_calib_rd_u8(blob + off + GLOBAL_MODE_OFF);
    out->frequency_index = kinect_calib_rd_u8(blob + off + GLOBAL_FREQ_INDEX_OFF);
    out->capture_num = kinect_calib_rd_u8(blob + off + GLOBAL_CAPTURE_NUM_OFF);
    for (int i = 0; i < 8; i++)
    {
        out->amplitude_coeff[i] =
            kinect_calib_rd_f32(blob + off + GLOBAL_AMPLITUDE_COEFF_OFF + i * 4);
        out->phase_coeff[i] =
            kinect_calib_rd_f32(blob + off + GLOBAL_PHASE_COEFF_OFF + i * 4);
    }
}

kinect_result_t kinect_calib_global_temp(const uint8_t *blob,
                                         size_t blob_len,
                                         int32_t calibration_mode,
                                         uint32_t frequency_index,
                                         kinect_calib_global_temp_t *out_blocks,
                                         size_t out_capacity,
                                         size_t *out_count)
{
    if (!blob || !out_blocks || !out_count)
        return KINECT_ERR_ARG;
    *out_count = 0;

    kinect_calib_global_temp_t found[KINECT_CALIB_MAX_TEMP_CAPTURES];
    size_t count = 0;
    size_t off = kinect_calib_find_block(blob, blob_len, 0,
                                         (uint8_t)KINECT_CALIB_BLOCK_GLOBAL_TEMP,
                                         (int)calibration_mode, (int)frequency_index,
                                         GLOBAL_MODE_OFF, GLOBAL_FREQ_INDEX_OFF);
    while (off != SIZE_MAX && count < KINECT_CALIB_MAX_TEMP_CAPTURES)
    {
        uint32_t block_size = kinect_calib_rd_u32(blob + off + CALIB_BLOCK_SIZE_OFF);
        /* find_block only guarantees the block fits in the blob and that the
           mode/freq bytes are in range, not that it is large enough for this
           fixed 96-byte layout -- check before reading the payload. */
        if (block_size < GLOBAL_BLOCK_BYTES)
            return KINECT_ERR_CALIBRATION;
        read_global_temp(blob, off, &found[count++]);
        off = kinect_calib_find_block(blob, blob_len, off + block_size,
                                      (uint8_t)KINECT_CALIB_BLOCK_GLOBAL_TEMP,
                                      (int)calibration_mode, (int)frequency_index,
                                      GLOBAL_MODE_OFF, GLOBAL_FREQ_INDEX_OFF);
    }

    if (count == 0)
        return KINECT_ERR_CALIBRATION;
    /* The scan above stops at KINECT_CALIB_MAX_TEMP_CAPTURES, so it cannot by
       itself tell a chain of exactly that many from one that keeps going. If
       another matching block still exists past the ones already collected,
       the chain is longer than any real device produces -- refuse rather than
       silently return only the first three. */
    if (off != SIZE_MAX)
        return KINECT_ERR_CALIBRATION;
    if (count > out_capacity)
        return KINECT_ERR_ARG;

    /* The chain does not guarantee capture order. Insertion sort: count <= 3. */
    for (size_t i = 1; i < count; i++)
    {
        kinect_calib_global_temp_t key = found[i];
        size_t j = i;
        while (j > 0 && found[j - 1].capture_num > key.capture_num)
        {
            found[j] = found[j - 1];
            j--;
        }
        found[j] = key;
    }

    for (size_t i = 0; i < count; i++)
        out_blocks[i] = found[i];
    *out_count = count;
    return KINECT_OK;
}

kinect_result_t kinect_calib_spatial_temp(const uint8_t *blob,
                                          size_t blob_len,
                                          int32_t calibration_mode,
                                          uint32_t frequency_index,
                                          kinect_calib_spatial_temp_t *out_header,
                                          int16_t *out_column_offsets,
                                          size_t out_capacity)
{
    if (!blob || !out_header)
        return KINECT_ERR_ARG;

    size_t off = kinect_calib_find_block(blob, blob_len, 0,
                                         (uint8_t)KINECT_CALIB_BLOCK_SPATIAL_TEMP,
                                         (int)calibration_mode, (int)frequency_index,
                                         SPATIAL_MODE_OFF, SPATIAL_FREQ_INDEX_OFF);
    if (off == SIZE_MAX)
        return KINECT_ERR_CALIBRATION;

    uint32_t block_size = kinect_calib_rd_u32(blob + off + CALIB_BLOCK_SIZE_OFF);
    /* Check the block is at least as large as the fixed header before reading
       nCols out of it -- find_block does not guarantee that. */
    if (block_size < SPATIAL_TABLE_OFF)
        return KINECT_ERR_CALIBRATION;
    uint16_t n_cols = kinect_calib_rd_u16(blob + off + SPATIAL_N_COLS_OFF);

    /* The trailing table's length is implied twice -- by nCols and by
       BlockSize. If they disagree, reading it would run into the next block.
       The guard above already makes block_size >= SPATIAL_TABLE_OFF true here,
       so this subtraction never actually wraps today -- but the comparison
       would still reject an undersized block on its own if that guard were
       ever removed, purely because unsigned wraparound sends the result to
       roughly 2^32, far past any n_cols * 2. Rewriting this to signed or
       size_t-safe arithmetic would drop that backstop without a single test
       noticing, since the guard above covers the same case today. */
    if ((size_t)(block_size - SPATIAL_TABLE_OFF) != (size_t)n_cols * 2u)
        return KINECT_ERR_CALIBRATION;

    memset(out_header, 0, sizeof *out_header);
    out_header->mode = kinect_calib_rd_u8(blob + off + SPATIAL_MODE_OFF);
    out_header->frequency_index = kinect_calib_rd_u8(blob + off + SPATIAL_FREQ_INDEX_OFF);
    out_header->frequency_raw_10khz = kinect_calib_rd_u16(blob + off + SPATIAL_FREQ_OFF);
    out_header->n_rows = kinect_calib_rd_u16(blob + off + SPATIAL_N_ROWS_OFF);
    out_header->n_cols = n_cols;
    out_header->offset_rows = kinect_calib_rd_u16(blob + off + SPATIAL_OFFSET_ROWS_OFF);
    out_header->offset_cols = kinect_calib_rd_u16(blob + off + SPATIAL_OFFSET_COLS_OFF);
    for (int i = 0; i < 4; i++)
        out_header->row_temp_coeff[i] =
            kinect_calib_rd_f32(blob + off + SPATIAL_ROW_TEMP_COEFF_OFF + i * 4);
    for (int i = 0; i < 10; i++)
        out_header->column_temp_coeff[i] =
            kinect_calib_rd_f32(blob + off + SPATIAL_COLUMN_TEMP_COEFF_OFF + i * 4);
    for (int i = 0; i < 3; i++)
        out_header->base_cal_temperature[i] =
            kinect_calib_rd_f32(blob + off + SPATIAL_BASE_CAL_TEMPERATURE_OFF + i * 4);

    if (!out_column_offsets)
        return KINECT_OK;
    if (out_capacity < (size_t)n_cols)
        return KINECT_ERR_ARG;

    const uint8_t *table = blob + off + SPATIAL_TABLE_OFF;
    for (uint16_t c = 0; c < n_cols; c++)
        out_column_offsets[c] = kinect_calib_rd_i16(table + (size_t)c * 2);

    return KINECT_OK;
}
