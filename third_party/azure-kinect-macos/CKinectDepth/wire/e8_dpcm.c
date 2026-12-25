#include "kinect_wire.h"

/* Sign-magnitude compact float at half the width of the 11-bit form:
   bit 7 sign, bits 6:4 exponent, bits 3:0 mantissa, implicit leading 1 at 16. */
static int32_t decode_sample_8bit(uint8_t code, uint8_t *saturated)
{
    uint32_t sign = (uint32_t)(code >> 7) & 1u;
    uint32_t exponent = (uint32_t)(code >> 4) & 7u;
    uint32_t mantissa = (uint32_t)code & 15u;

    if (saturated)
        *saturated = (uint8_t)(code == 0x80u);

    int32_t value = (int32_t)mantissa;
    if (exponent > 0)
        value = (int32_t)((16u + mantissa) << (exponent - 1u));
    return sign ? -value : value;
}

kinect_result_t kinect_wire_decode_e8_dpcm(const uint8_t *body,
                                           size_t body_len,
                                           uint32_t width,
                                           int32_t *out_samples,
                                           uint8_t *out_saturated,
                                           size_t out_capacity,
                                           size_t *out_count)
{
    if (!body || !out_samples || !out_count || width == 0)
        return KINECT_ERR_ARG;
    if (body_len % (size_t)width != 0)
        return KINECT_ERR_FRAME;
    if (body_len > out_capacity)
        return KINECT_ERR_ARG;

    /* Pass 1: every byte is a residual, not a sample. */
    for (size_t i = 0; i < body_len; i++)
    {
        uint8_t sat = 0;
        out_samples[i] = decode_sample_8bit(body[i], &sat);
        if (out_saturated)
            out_saturated[i] = sat;
    }

    /* Pass 2: accumulate down each column. Reading out_samples[i - width]
       rather than the raw byte is what makes this predictive -- the predictor
       is the reconstructed pixel above, not the residual above. */
    for (size_t i = (size_t)width; i < body_len; i++)
        out_samples[i] += out_samples[i - (size_t)width];

    *out_count = body_len;
    return KINECT_OK;
}
