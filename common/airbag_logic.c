/**
 * @file    airbag_logic.c
 * @brief   Airbag node crash detection without any hardware access.
 */
#include "airbag_logic.h"

int64_t airbag_raw_mag_sq(int16_t x, int16_t y, int16_t z)
{
    return (int64_t)x * x + (int64_t)y * y + (int64_t)z * z;
}

bool airbag_is_crash(int16_t x, int16_t y, int16_t z)
{
    return airbag_raw_mag_sq(x, y, z) > AIRBAG_CRASH_RAW_SQ_THRESHOLD;
}
