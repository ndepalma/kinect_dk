#include "kinect_wire.h"

kinect_result_t kinect_wire_bin_2x2(const int32_t *in_samples,
                                    const uint8_t *in_saturated,
                                    uint32_t width,
                                    uint32_t height,
                                    int32_t *out_samples,
                                    uint8_t *out_saturated,
                                    size_t out_capacity)
{
    if (!in_samples || !out_samples)
        return KINECT_ERR_ARG;
    if (out_saturated && !in_saturated)
        return KINECT_ERR_ARG;
    if (width == 0u || height == 0u || (width % 2u) != 0u || (height % 2u) != 0u)
        return KINECT_ERR_ARG;

    size_t out_width = (size_t)width / 2u;
    size_t out_height = (size_t)height / 2u;
    if (out_width * out_height > out_capacity)
        return KINECT_ERR_ARG;

    for (size_t row = 0; row < out_height; row++)
    {
        const int32_t *top = in_samples + (2 * row) * (size_t)width;
        const int32_t *bottom = top + width;
        const uint8_t *sat_top = in_saturated
                                     ? in_saturated + (2 * row) * (size_t)width
                                     : NULL;
        const uint8_t *sat_bottom = sat_top ? sat_top + width : NULL;

        for (size_t col = 0; col < out_width; col++)
        {
            size_t left = 2 * col;
            /* Both reads happen before either write, and the write index is
               always below the block's last read index, so writing into the
               input buffer is safe. */
            int32_t sum = top[left] + top[left + 1] + bottom[left] + bottom[left + 1];
            uint8_t sat = 0;
            if (sat_top)
                sat = (uint8_t)(sat_top[left] || sat_top[left + 1] ||
                                sat_bottom[left] || sat_bottom[left + 1]);

            out_samples[row * out_width + col] = sum;
            if (out_saturated)
                out_saturated[row * out_width + col] = sat;
        }
    }
    return KINECT_OK;
}
