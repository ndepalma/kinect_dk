#include <string.h>

#include "kinect_wire.h"

/* Footer layout, offsets from the footer start (raw_frame_bytes - 40):
     +0  magic "MRMF"            +4  payload size (u16)   +6  version (u16)
     +8  centre of exposure (u64)
     +16 sensor temperature (f32)                         +20 laser temp 0 (f32)
     +24 unidentified (f32)                                +28 laser temp 1 (f32)
     +32 USB start-of-frame tick (u64)
   Only the three temperatures are used. */
#define FOOTER_SENSOR_TEMP_OFF 16
#define FOOTER_LASER_TEMP0_OFF 20
#define FOOTER_LASER_TEMP1_OFF 28

static float read_f32_le(const uint8_t *p)
{
    uint32_t bits = (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                    ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    float value;
    memcpy(&value, &bits, sizeof value);
    return value;
}

static size_t plane_header_bytes(const kinect_depth_mode_info_t *info)
{
    return info->wire_format == KINECT_WIRE_E12BIT
               ? (size_t)KINECT_E12_PLANE_HEADER_BYTES
               : (size_t)KINECT_E8_PLANE_HEADER_BYTES;
}

kinect_result_t kinect_frame_plane(kinect_depth_mode_t mode,
                                   const uint8_t *raw,
                                   size_t raw_len,
                                   uint32_t frequency_index,
                                   uint32_t tap,
                                   const uint8_t **out_body,
                                   size_t *out_body_len)
{
    const kinect_depth_mode_info_t *info = kinect_depth_mode_info(mode);
    if (!info || !raw || !out_body || !out_body_len)
        return KINECT_ERR_ARG;
    if (raw_len < info->raw_frame_bytes)
        return KINECT_ERR_FRAME;
    if (tap >= 3u)
        return KINECT_ERR_ARG;
    /* A frame carries at most three frequencies. Bounding frequency_index here,
       before the multiply, matters beyond input validation: unchecked, it can
       wrap uint32_t back into range (3 * 1431655766 == 2^32 + 2) and hand back
       a plausible but wrong plane instead of an error. */
    if (frequency_index >= 3u)
        return KINECT_ERR_ARG;

    uint32_t plane_index = frequency_index * 3u + tap;
    if (plane_index >= info->plane_count)
        return KINECT_ERR_ARG;

    size_t payload = info->raw_frame_bytes - (size_t)KINECT_FRAME_FOOTER_BYTES;
    size_t plane_size = payload / info->plane_count;
    size_t header = plane_header_bytes(info);
    if (plane_size <= header)
        return KINECT_ERR_FRAME;

    *out_body = raw + (size_t)plane_index * plane_size + header;
    *out_body_len = plane_size - header;
    return KINECT_OK;
}

kinect_result_t kinect_frame_temps(kinect_depth_mode_t mode,
                                   const uint8_t *raw,
                                   size_t raw_len,
                                   kinect_frame_temps_t *out_temps)
{
    const kinect_depth_mode_info_t *info = kinect_depth_mode_info(mode);
    if (!info || !raw || !out_temps)
        return KINECT_ERR_ARG;
    if (raw_len < info->raw_frame_bytes)
        return KINECT_ERR_FRAME;

    const uint8_t *footer = raw + info->raw_frame_bytes - KINECT_FRAME_FOOTER_BYTES;
    if (memcmp(footer, "MRMF", 4) != 0)
        return KINECT_ERR_FRAME;

    out_temps->sensor_temp_c = (double)read_f32_le(footer + FOOTER_SENSOR_TEMP_OFF);
    out_temps->laser_temp0_c = (double)read_f32_le(footer + FOOTER_LASER_TEMP0_OFF);
    out_temps->laser_temp1_c = (double)read_f32_le(footer + FOOTER_LASER_TEMP1_OFF);
    return KINECT_OK;
}
