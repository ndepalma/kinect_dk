/* kinect_depth.h -- core types for the azure-kinect-macos depth pipeline. */
#ifndef KINECT_DEPTH_H
#define KINECT_DEPTH_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define KINECT_VERSION_MAJOR 0
#define KINECT_VERSION_MINOR 1
#define KINECT_VERSION_PATCH 0
#define KINECT_VERSION_STRING "0.1.0"

/* Runtime counterpart of KINECT_VERSION_STRING. A caller that links the dylib
   compares the two to detect a header/binary mismatch. */
const char *kinect_version_string(void);

/* --- Result codes ------------------------------------------------------- */

typedef enum {
    KINECT_OK = 0,
    KINECT_ERR_ARG = 1,          /* null pointer, bad size, out-of-range enum */
    KINECT_ERR_FRAME = 2,        /* raw frame too short or structurally wrong */
    KINECT_ERR_CALIBRATION = 3,  /* calibration blob malformed or incomplete */
    KINECT_ERR_UNSUPPORTED = 4,  /* well-formed but not a shape this port handles */
    KINECT_ERR_MEMORY = 5        /* allocation failed */
} kinect_result_t;

/* Static, human-readable name for a result code. Never NULL. */
const char *kinect_result_string(kinect_result_t result);

/* --- Depth modes -------------------------------------------------------- */

typedef enum {
    KINECT_MODE_NFOV_2X2BINNED = 0,
    KINECT_MODE_NFOV_UNBINNED = 1,
    KINECT_MODE_WFOV_2X2BINNED = 2,
    KINECT_MODE_WFOV_UNBINNED = 3,
    KINECT_MODE_PASSIVE_IR = 4,
    KINECT_MODE_COUNT = 5
} kinect_depth_mode_t;

typedef enum {
    /* Five 12-bit compact floats packed into every eight bytes. */
    KINECT_WIRE_E12BIT = 0,
    /* One byte per sample, each a vertical DPCM residual. WFOV_UNBINNED only. */
    KINECT_WIRE_E8BIT_DPCM = 1
} kinect_wire_format_t;

#define KINECT_FRAME_FOOTER_BYTES 40
#define KINECT_E12_PLANE_HEADER_BYTES 256
#define KINECT_E8_PLANE_HEADER_BYTES 160

typedef struct {
    const char *name;
    /* Index used to select this mode's per-mode calibration blocks. -1 when the
       mode has none (PASSIVE_IR). Not the same numbering as the enum above --
       it is the device's own, and is non-contiguous. */
    int32_t calibration_mode;
    /* Mode value written to the sensor in the USB start-stream command. */
    uint32_t sensor_mode;
    size_t raw_frame_bytes;
    /* Output grid, after any host-side binning. */
    uint32_t width;
    uint32_t height;
    /* Sample grid as it arrives on the wire, before host-side binning. */
    uint32_t sensor_width;
    uint32_t sensor_height;
    kinect_wire_format_t wire_format;
    /* 2 when the host must sum 2x2 sample blocks after decode, else 1. */
    uint32_t host_bin;
    /* Scale between the calibration lens grid and this mode's output grid. */
    uint32_t grid_bin;
    /* 9 for ToF modes (3 taps x 3 modulation frequencies), 1 for PASSIVE_IR. */
    uint32_t plane_count;
} kinect_depth_mode_info_t;

/* Returns NULL if mode is out of range. The returned pointer is static. */
const kinect_depth_mode_info_t *kinect_depth_mode_info(kinect_depth_mode_t mode);

/* Modulation frequencies in units of 10 kHz: 198, 189 and 54 MHz. Identical
   across all four ToF modes. Indexed by frequency index 0..2. */
extern const uint32_t KINECT_MODULATION_FREQ_10KHZ[3];

#ifdef __cplusplus
}
#endif

#endif /* KINECT_DEPTH_H */
