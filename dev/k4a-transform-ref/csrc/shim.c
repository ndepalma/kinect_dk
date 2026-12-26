/* Glue for the vendored libk4a transformation code (test-only).
 *
 * transformation.c references Microsoft's GPU transform engine (tewrapper_*) and the
 * k4a_image API; the harness never takes those paths (gpu_optimization = false, no
 * k4a_image_t inputs), so they are stubbed. The asserts pin the enum values and the
 * struct layout the Rust FFI hard-codes. */
#include <k4ainternal/transformation.h>
#include <k4ainternal/tewrapper.h>
#include <k4ainternal/image.h>
#include <stddef.h>
#include <stdlib.h>

tewrapper_t tewrapper_create(k4a_transform_engine_calibration_t *calibration)
{
    (void)calibration;
    return NULL;
}

void tewrapper_destroy(tewrapper_t handle)
{
    (void)handle;
}

k4a_result_t tewrapper_process_frame(tewrapper_t handle,
                                     k4a_transform_engine_type_t type,
                                     const void *depth_image_data,
                                     size_t depth_image_size,
                                     const void *image2_data,
                                     size_t image2_size,
                                     void *transformed_image_data,
                                     size_t transformed_image_size,
                                     void *transformed_image2_data,
                                     size_t transformed_image2_size,
                                     k4a_transform_engine_interpolation_t interpolation,
                                     uint32_t invalid_value)
{
    (void)handle, (void)type, (void)depth_image_data, (void)depth_image_size, (void)image2_data, (void)image2_size;
    (void)transformed_image_data, (void)transformed_image_size, (void)transformed_image2_data;
    (void)transformed_image2_size, (void)interpolation, (void)invalid_value;
    return K4A_RESULT_FAILED;
}

uint8_t *image_get_buffer(k4a_image_t image_handle)
{
    (void)image_handle;
    abort();
}

int image_get_width_pixels(k4a_image_t image_handle)
{
    (void)image_handle;
    abort();
}

int image_get_height_pixels(k4a_image_t image_handle)
{
    (void)image_handle;
    abort();
}

_Static_assert(K4A_DEPTH_MODE_NFOV_2X2BINNED == 1 && K4A_DEPTH_MODE_PASSIVE_IR == 5, "depth mode values");
_Static_assert(K4A_COLOR_RESOLUTION_720P == 1 && K4A_COLOR_RESOLUTION_3072P == 6, "color resolution values");
_Static_assert(K4A_IMAGE_FORMAT_COLOR_BGRA32 == 3 && K4A_IMAGE_FORMAT_DEPTH16 == 4, "image format values");
_Static_assert(K4A_IMAGE_FORMAT_CUSTOM8 == 6 && K4A_IMAGE_FORMAT_CUSTOM16 == 7, "image format values");
_Static_assert(K4A_CALIBRATION_LENS_DISTORTION_MODEL_RATIONAL_6KT == 3, "lens model values");
_Static_assert(K4A_CALIBRATION_LENS_DISTORTION_MODEL_BROWN_CONRADY == 4, "lens model values");
_Static_assert(K4A_CALIBRATION_TYPE_DEPTH == 0 && K4A_CALIBRATION_TYPE_COLOR == 1, "calibration type values");
_Static_assert(K4A_BUFFER_RESULT_SUCCEEDED == 0 && K4A_RESULT_SUCCEEDED == 0, "result values");

size_t k4a_ref_sizeof_calibration(void)
{
    return sizeof(k4a_calibration_t);
}

size_t k4a_ref_offsetof_depth_mode(void)
{
    return offsetof(k4a_calibration_t, depth_mode);
}
