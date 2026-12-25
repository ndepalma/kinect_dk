#include "kinect_depth.h"

const uint32_t KINECT_MODULATION_FREQ_10KHZ[3] = {19800u, 18900u, 5400u};

/* name, calibration_mode, sensor_mode, raw_frame_bytes,
   width, height, sensor_width, sensor_height,
   wire_format, host_bin, grid_bin, plane_count */
static const kinect_depth_mode_info_t g_modes[KINECT_MODE_COUNT] = {
    {"NFOV_2X2BINNED", 1, 4u, 5310760u, 320u, 288u, 640u, 576u,
     KINECT_WIRE_E12BIT, 2u, 2u, 9u},
    {"NFOV_UNBINNED", 4, 4u, 5310760u, 640u, 576u, 640u, 576u,
     KINECT_WIRE_E12BIT, 1u, 1u, 9u},
    {"WFOV_2X2BINNED", 7, 7u, 3777232u, 512u, 512u, 512u, 512u,
     KINECT_WIRE_E12BIT, 1u, 2u, 9u},
    {"WFOV_UNBINNED", 5, 5u, 9438664u, 1024u, 1024u, 1024u, 1024u,
     KINECT_WIRE_E8BIT_DPCM, 1u, 1u, 9u},
    {"PASSIVE_IR", -1, 3u, 1678024u, 1024u, 1024u, 1024u, 1024u,
     KINECT_WIRE_E12BIT, 1u, 1u, 1u},
};

const kinect_depth_mode_info_t *kinect_depth_mode_info(kinect_depth_mode_t mode)
{
    if ((int)mode < 0 || (int)mode >= (int)KINECT_MODE_COUNT)
        return NULL;
    return &g_modes[(int)mode];
}

const char *kinect_result_string(kinect_result_t result)
{
    switch (result)
    {
    case KINECT_OK:
        return "ok";
    case KINECT_ERR_ARG:
        return "invalid argument";
    case KINECT_ERR_FRAME:
        return "malformed raw frame";
    case KINECT_ERR_CALIBRATION:
        return "malformed calibration data";
    case KINECT_ERR_UNSUPPORTED:
        return "unsupported by this implementation";
    case KINECT_ERR_MEMORY:
        return "out of memory";
    }
    return "unknown result";
}
