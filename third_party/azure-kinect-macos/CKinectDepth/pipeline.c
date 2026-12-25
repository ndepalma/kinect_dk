#include "kinect_pipeline.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "kinect_calibration.h"
#include "kinect_stages.h"
#include "kinect_wire.h"

/* PASSIVE_IR samples are signed sensor counts. Negatives are noise around
   zero and clamp to 0; the top of the range is the signed 16-bit maximum, so a
   saturated pixel is distinguishable from one that merely read high. */
#define PASSIVE_IR_MAX 32767

struct kinect_depth {
    kinect_depth_mode_t mode;
    const kinect_depth_mode_info_t *info;
    kinect_depth_options_t options;

    size_t pixels;         /* output grid */
    size_t tap_capacity;   /* >= pixels; padded when a tap buffer is a decode target */
    size_t decode_capacity;
    uint32_t binning_shift;

    kinect_calib_geometry_t geometry;
    kinect_calib_global_temp_t captures[3][3];   /* [frequency][tap] */
    kinect_calib_spatial_temp_t spatial[3];
    kinect_filter_params_t filter;

    /* One allocation per element type, so alignment needs no arithmetic. */
    double *doubles;
    int32_t *ints;
    float *floats;
    uint8_t *bytes;

    int32_t *samples;      /* sensor grid, only when the mode is host-binned */
    int32_t *taps[3];
    float *p0[3];
    double *r;
    double *im;
    double *amplitude;
    double *amplitude_sum;
    double *cos_map;
    double *phase[3];
    double *filter_scratch;
    size_t filter_scratch_count;
    uint8_t *sample_flags;
    uint8_t *plane_flags;
    uint8_t *invalid;
};

static void release(kinect_depth_t *engine)
{
    if (engine == NULL) {
        return;
    }
    free(engine->doubles);
    free(engine->ints);
    free(engine->floats);
    free(engine->bytes);
    free(engine);
}

kinect_depth_options_t kinect_depth_default_options(void)
{
    kinect_depth_options_t options;
    options.enable_filter = true;
    options.enable_edge_mask = true;
    options.backend = KINECT_BACKEND_AUTO;
    return options;
}

size_t kinect_depth_pixel_count(const kinect_depth_t *engine)
{
    return (engine == NULL) ? 0u : engine->pixels;
}

/* Read the three per-mode calibration blocks for one frequency, checking that
   each describes this mode's grid rather than some other capture's. */
static kinect_result_t load_frequency(kinect_depth_t *engine,
                                      const uint8_t *blob, size_t blob_len,
                                      uint32_t frequency,
                                      uint16_t *inout_offset_cols,
                                      uint16_t *inout_offset_rows)
{
    const kinect_depth_mode_info_t *info = engine->info;

    kinect_calib_spatial_temp_t spatial;
    kinect_result_t rc = kinect_calib_spatial_temp(blob, blob_len, info->calibration_mode,
                                                   frequency, &spatial, NULL, 0);
    if (rc != KINECT_OK) {
        return rc;
    }
    if (spatial.n_rows != (uint16_t)info->height || spatial.n_cols != (uint16_t)info->width) {
        return KINECT_ERR_CALIBRATION;
    }
    if (spatial.frequency_raw_10khz != (uint16_t)KINECT_MODULATION_FREQ_10KHZ[frequency]) {
        return KINECT_ERR_CALIBRATION;
    }
    if (frequency == 0) {
        *inout_offset_cols = spatial.offset_cols;
        *inout_offset_rows = spatial.offset_rows;
    } else if (spatial.offset_cols != *inout_offset_cols ||
               spatial.offset_rows != *inout_offset_rows) {
        /* One cos(alpha) map serves all three frequencies. */
        return KINECT_ERR_CALIBRATION;
    }
    engine->spatial[frequency] = spatial;

    size_t capture_count = 0;
    rc = kinect_calib_global_temp(blob, blob_len, info->calibration_mode, frequency,
                                  engine->captures[frequency], 3, &capture_count);
    if (rc != KINECT_OK) {
        return rc;
    }
    if (capture_count != 3) {
        /* One capture per tap. Approximating the missing one would hide a
           broken blob behind plausible-looking depth. */
        return KINECT_ERR_CALIBRATION;
    }

    kinect_calib_p0_header_t header;
    rc = kinect_calib_p0_table(blob, blob_len, info->calibration_mode, frequency,
                               &header, NULL, 0);
    if (rc != KINECT_OK) {
        return rc;
    }
    if (header.n_rows != (uint16_t)info->height || header.n_cols != (uint16_t)info->width) {
        return KINECT_ERR_CALIBRATION;
    }
    return kinect_calib_p0_table(blob, blob_len, info->calibration_mode, frequency,
                                 &header, engine->p0[frequency], engine->pixels);
}

kinect_result_t kinect_depth_create(const uint8_t *calibration,
                                    size_t cal_len,
                                    kinect_depth_mode_t mode,
                                    const kinect_depth_options_t *options,
                                    kinect_depth_t **out_depth)
{
    if (out_depth == NULL) {
        return KINECT_ERR_ARG;
    }

    const kinect_depth_mode_info_t *info = kinect_depth_mode_info(mode);
    if (info == NULL) {
        return KINECT_ERR_ARG;
    }

    const kinect_depth_options_t resolved = (options != NULL) ? *options
                                                              : kinect_depth_default_options();
    if (resolved.backend == KINECT_BACKEND_METAL) {
        /* Plan 4 adds it. Quietly running the CPU path would make a backend
           comparison meaningless. */
        return KINECT_ERR_UNSUPPORTED;
    }
    if (resolved.backend != KINECT_BACKEND_AUTO && resolved.backend != KINECT_BACKEND_CPU) {
        return KINECT_ERR_ARG;
    }

    const bool is_passive = (info->calibration_mode < 0);
    if (calibration == NULL && !is_passive) {
        return KINECT_ERR_ARG;
    }

    kinect_depth_t *engine = calloc(1, sizeof(*engine));
    if (engine == NULL) {
        return KINECT_ERR_MEMORY;
    }
    engine->mode = mode;
    engine->info = info;
    engine->options = resolved;
    engine->pixels = (size_t)info->width * (size_t)info->height;
    engine->binning_shift = (info->host_bin == 2u) ? 2u : 0u;

    const size_t sensor_pixels = (size_t)info->sensor_width * (size_t)info->sensor_height;
    /* E12 decodes five samples per eight bytes, so the last group can overrun
       the sample count; the decode target must hold the whole final group. */
    engine->decode_capacity = (info->wire_format == KINECT_WIRE_E12BIT)
        ? ((sensor_pixels + 4u) / 5u) * 5u
        : sensor_pixels;
    engine->tap_capacity = (info->host_bin == 2u) ? engine->pixels : engine->decode_capacity;

    size_t int_count = 3u * engine->tap_capacity;
    size_t byte_count = engine->tap_capacity + engine->pixels;   /* plane_flags, invalid */
    if (info->host_bin == 2u) {
        int_count += engine->decode_capacity;
        byte_count += engine->decode_capacity;
    }

    size_t double_count = 0;
    size_t float_count = 0;
    if (!is_passive) {
        engine->filter_scratch_count = kinect_stage_filter_scratch_count(info->width, info->height);
        double_count = 5u * engine->pixels          /* r, im, amplitude, amplitude_sum, cos_map */
                     + 3u * engine->pixels          /* phase */
                     + engine->filter_scratch_count;
        float_count = 3u * engine->pixels;
    }

    engine->ints = calloc(int_count, sizeof(int32_t));
    engine->bytes = calloc(byte_count, sizeof(uint8_t));
    engine->doubles = (double_count > 0) ? calloc(double_count, sizeof(double)) : NULL;
    engine->floats = (float_count > 0) ? calloc(float_count, sizeof(float)) : NULL;
    if (engine->ints == NULL || engine->bytes == NULL ||
        (double_count > 0 && engine->doubles == NULL) ||
        (float_count > 0 && engine->floats == NULL)) {
        release(engine);
        return KINECT_ERR_MEMORY;
    }

    int32_t *next_int = engine->ints;
    for (int t = 0; t < 3; ++t) {
        engine->taps[t] = next_int;
        next_int += engine->tap_capacity;
    }
    uint8_t *next_byte = engine->bytes;
    engine->plane_flags = next_byte; next_byte += engine->tap_capacity;
    engine->invalid = next_byte;     next_byte += engine->pixels;
    if (info->host_bin == 2u) {
        engine->samples = next_int;
        engine->sample_flags = next_byte;
    }

    if (!is_passive) {
        double *next = engine->doubles;
        engine->r = next;             next += engine->pixels;
        engine->im = next;            next += engine->pixels;
        engine->amplitude = next;     next += engine->pixels;
        engine->amplitude_sum = next; next += engine->pixels;
        engine->cos_map = next;       next += engine->pixels;
        for (int f = 0; f < 3; ++f) {
            engine->phase[f] = next;
            next += engine->pixels;
        }
        engine->filter_scratch = next;

        float *next_float = engine->floats;
        for (int f = 0; f < 3; ++f) {
            engine->p0[f] = next_float;
            next_float += engine->pixels;
        }

        kinect_result_t rc = kinect_calib_geometry(calibration, cal_len, &engine->geometry);
        if (rc != KINECT_OK) {
            release(engine);
            return rc;
        }

        uint16_t offset_cols = 0, offset_rows = 0;
        for (uint32_t f = 0; f < 3; ++f) {
            rc = load_frequency(engine, calibration, cal_len, f, &offset_cols, &offset_rows);
            if (rc != KINECT_OK) {
                release(engine);
                return rc;
            }
        }

        rc = kinect_filter_default_params(mode, &engine->filter);
        if (rc != KINECT_OK) {
            release(engine);
            return rc;
        }

        rc = kinect_lens_cos_map(&engine->geometry, offset_cols, offset_rows, info->grid_bin,
                                 info->width, info->height, engine->cos_map, engine->pixels);
        if (rc != KINECT_OK) {
            release(engine);
            return rc;
        }
    }

    *out_depth = engine;
    return KINECT_OK;
}

void kinect_depth_destroy(kinect_depth_t *engine)
{
    release(engine);
}

static uint16_t to_uint16(double value, double maximum)
{
    if (!(value > 0.0)) {
        return 0u;
    }
    const double rounded = floor(value + 0.5);
    return (rounded >= maximum) ? (uint16_t)maximum : (uint16_t)rounded;
}

/* Decode one tap plane onto the output grid, folding its saturation flags into
   the frame's invalid mask. */
static kinect_result_t load_tap(kinect_depth_t *engine,
                                const uint8_t *raw, size_t raw_len,
                                uint32_t frequency, uint32_t tap)
{
    const kinect_depth_mode_info_t *info = engine->info;
    const uint8_t *body = NULL;
    size_t body_len = 0;

    kinect_result_t rc = kinect_frame_plane(engine->mode, raw, raw_len, frequency, tap,
                                            &body, &body_len);
    if (rc != KINECT_OK) {
        return rc;
    }

    const bool binned = (info->host_bin == 2u);
    int32_t *destination = binned ? engine->samples : engine->taps[tap];
    uint8_t *flags = binned ? engine->sample_flags : engine->plane_flags;
    const size_t capacity = binned ? engine->decode_capacity : engine->tap_capacity;
    size_t written = 0;

    if (info->wire_format == KINECT_WIRE_E12BIT) {
        rc = kinect_wire_decode_e12(body, body_len, destination, flags, capacity, &written);
    } else {
        rc = kinect_wire_decode_e8_dpcm(body, body_len, info->sensor_width,
                                        destination, flags, capacity, &written);
    }
    if (rc != KINECT_OK) {
        return rc;
    }

    if (binned) {
        rc = kinect_wire_bin_2x2(engine->samples, engine->sample_flags,
                                 info->sensor_width, info->sensor_height,
                                 engine->taps[tap], engine->plane_flags, engine->pixels);
        if (rc != KINECT_OK) {
            return rc;
        }
    }

    for (size_t k = 0; k < engine->pixels; ++k) {
        engine->invalid[k] |= engine->plane_flags[k];
    }
    return KINECT_OK;
}

static kinect_result_t process_passive(kinect_depth_t *engine,
                                       const uint8_t *raw, size_t raw_len,
                                       uint16_t *out_amplitude)
{
    memset(engine->invalid, 0, engine->pixels);
    kinect_result_t rc = load_tap(engine, raw, raw_len, 0u, 0u);
    if (rc != KINECT_OK) {
        return rc;
    }
    for (size_t k = 0; k < engine->pixels; ++k) {
        const int32_t sample = engine->taps[0][k];
        out_amplitude[k] = engine->invalid[k]
            ? (uint16_t)PASSIVE_IR_MAX
            : to_uint16((double)sample, (double)PASSIVE_IR_MAX);
    }
    return KINECT_OK;
}

kinect_result_t kinect_depth_process(kinect_depth_t *engine,
                                     const uint8_t *raw,
                                     size_t raw_len,
                                     uint16_t *out_depth_mm,
                                     uint16_t *out_amplitude,
                                     size_t out_capacity)
{
    if (engine == NULL || raw == NULL || out_capacity < engine->pixels) {
        return KINECT_ERR_ARG;
    }
    if (out_depth_mm == NULL && out_amplitude == NULL) {
        return KINECT_ERR_ARG;
    }

    if (engine->info->calibration_mode < 0) {
        if (out_depth_mm != NULL) {
            return KINECT_ERR_ARG;
        }
        return process_passive(engine, raw, raw_len, out_amplitude);
    }

    kinect_frame_temps_t temps;
    kinect_result_t rc = kinect_frame_temps(engine->mode, raw, raw_len, &temps);
    if (rc != KINECT_OK) {
        return rc;
    }

    memset(engine->invalid, 0, engine->pixels);
    memset(engine->amplitude_sum, 0, engine->pixels * sizeof(double));

    for (uint32_t f = 0; f < 3; ++f) {
        for (uint32_t t = 0; t < 3; ++t) {
            rc = load_tap(engine, raw, raw_len, f, t);
            if (rc != KINECT_OK) {
                return rc;
            }
        }

        double gain[3];
        double phase_offset[3];
        for (int t = 0; t < 3; ++t) {
            gain[t] = kinect_temp_poly(engine->captures[f][t].amplitude_coeff, &temps);
            phase_offset[t] = kinect_temp_poly(engine->captures[f][t].phase_coeff, &temps);
        }

        kinect_demod_basis_t basis;
        rc = kinect_demod_basis(gain, phase_offset, engine->binning_shift, &basis);
        if (rc != KINECT_OK) {
            return rc;
        }

        rc = kinect_stage_demodulate(&basis, engine->taps[0], engine->taps[1], engine->taps[2],
                                     engine->pixels, engine->r, engine->im);
        if (rc != KINECT_OK) {
            return rc;
        }

        rc = kinect_stage_calibrate(&engine->spatial[f], engine->p0[f], temps.sensor_temp_c,
                                    engine->info->width, engine->info->height,
                                    engine->r, engine->im,
                                    engine->phase[f], engine->amplitude);
        if (rc != KINECT_OK) {
            return rc;
        }

        if (engine->options.enable_filter) {
            rc = kinect_stage_filter(&engine->filter, engine->phase[f], engine->amplitude,
                                     engine->info->width, engine->info->height,
                                     engine->phase[f],
                                     engine->options.enable_edge_mask ? engine->invalid : NULL,
                                     engine->filter_scratch, engine->filter_scratch_count);
            if (rc != KINECT_OK) {
                return rc;
            }
        }

        for (size_t k = 0; k < engine->pixels; ++k) {
            engine->amplitude_sum[k] += engine->amplitude[k];
        }
    }

    /* r and im are dead once the last frequency is calibrated, so the radial
       distance and the projected depth reuse them. */
    double *radial = engine->r;
    rc = kinect_stage_unwrap(engine->phase[0], engine->phase[1], engine->phase[2],
                             KINECT_MODULATION_FREQ_10KHZ, engine->pixels, radial);
    if (rc != KINECT_OK) {
        return rc;
    }

    rc = kinect_stage_project(radial, engine->cos_map, engine->pixels, radial);
    if (rc != KINECT_OK) {
        return rc;
    }

    for (size_t k = 0; k < engine->pixels; ++k) {
        if (out_depth_mm != NULL) {
            out_depth_mm[k] = engine->invalid[k] ? 0u : to_uint16(radial[k], 65535.0);
        }
        if (out_amplitude != NULL) {
            out_amplitude[k] = to_uint16(engine->amplitude_sum[k] / 3.0 * KINECT_AB_SCALE,
                                         65535.0);
        }
    }
    return KINECT_OK;
}
