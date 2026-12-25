#include "kinect_wire.h"

#define E12_BYTES_PER_GROUP 8
#define E12_SAMPLES_PER_GROUP 5

/* Sign-magnitude compact float, 11 significant bits of a 12-bit field:
   bit 10 sign, bits 9:7 exponent, bits 6:0 mantissa. A zero exponent means the
   mantissa is the magnitude; any higher exponent restores the implicit leading
   1 and shifts left by exponent - 1. */
static int32_t decode_sample_11bit(uint32_t code, uint8_t *saturated)
{
    uint32_t sign = (code >> 10) & 1u;
    uint32_t exponent = (code >> 7) & 7u;
    uint32_t mantissa = code & 127u;

    if (saturated)
        *saturated = (uint8_t)(code == 1024u);

    int32_t value = (int32_t)mantissa;
    if (exponent > 0)
        value = (int32_t)((128u + mantissa) << (exponent - 1u));
    return sign ? -value : value;
}

/* Lanes 0..3 take their high 8 bits from successive bytes of word0 and their
   low 4 bits from successive nibbles of word1 starting at bit 8. Lane 4 takes
   both halves from word1: high 8 bits from its low byte, low 4 bits from its
   bits 27:24. Bits 31:28 of word1 are unused. */
static void unpack_group(uint32_t word0, uint32_t word1, uint32_t codes[E12_SAMPLES_PER_GROUP])
{
    for (int lane = 0; lane < 4; lane++)
    {
        uint32_t high = (word0 >> (8 * lane)) & 0xffu;
        uint32_t low = (word1 >> (8 + 4 * lane)) & 0xfu;
        codes[lane] = (high << 4) | low;
    }
    codes[4] = ((word1 & 0xffu) << 4) | ((word1 >> 24) & 0xfu);
}

static uint32_t read_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

kinect_result_t kinect_wire_decode_e12(const uint8_t *body,
                                       size_t body_len,
                                       int32_t *out_samples,
                                       uint8_t *out_saturated,
                                       size_t out_capacity,
                                       size_t *out_count)
{
    if (!body || !out_samples || !out_count)
        return KINECT_ERR_ARG;
    if (body_len % E12_BYTES_PER_GROUP != 0)
        return KINECT_ERR_FRAME;

    size_t groups = body_len / E12_BYTES_PER_GROUP;
    size_t samples = groups * E12_SAMPLES_PER_GROUP;
    if (samples > out_capacity)
        return KINECT_ERR_ARG;

    for (size_t g = 0; g < groups; g++)
    {
        const uint8_t *p = body + g * E12_BYTES_PER_GROUP;
        uint32_t codes[E12_SAMPLES_PER_GROUP];
        unpack_group(read_u32_le(p), read_u32_le(p + 4), codes);

        for (int lane = 0; lane < E12_SAMPLES_PER_GROUP; lane++)
        {
            size_t index = g * E12_SAMPLES_PER_GROUP + (size_t)lane;
            uint8_t sat = 0;
            out_samples[index] = decode_sample_11bit(codes[lane], &sat);
            if (out_saturated)
                out_saturated[index] = sat;
        }
    }

    *out_count = samples;
    return KINECT_OK;
}
