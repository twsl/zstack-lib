#include "utils.h"
#include "hal_adc.h"

/* utils.c defines the compatibility function itself; callers use the macro. */
#ifdef mapRange
#undef mapRange
#endif

int32 mapRangeInt(int32 in_min, int32 in_max, int32 out_min, int32 out_max, int32 value) {
    if (in_min == in_max) {
        return out_min;
    }

    // Clamp to the input range first, including reversed input ranges.
    if (in_min < in_max) {
        if (value <= in_min) {
            return out_min;
        }
        if (value >= in_max) {
            return out_max;
        }
    } else {
        if (value >= in_min) {
            return out_min;
        }
        if (value <= in_max) {
            return out_max;
        }
    }

    const int32 in_span = in_max - in_min;
    const int32 out_span = out_max - out_min;
    const int32 offset = value - in_min;
    int32 result = out_min + (offset * out_span) / in_span;

    if (out_min <= out_max) {
        if (result < out_min) {
            return out_min;
        }
        if (result > out_max) {
            return out_max;
        }
    } else {
        if (result > out_min) {
            return out_min;
        }
        if (result < out_max) {
            return out_max;
        }
    }
    return result;
}

float mapRangeFloat(float in_min, float in_max, float out_min, float out_max, float value) {
    if (in_min == in_max) {
        return out_min;
    }

    float result = out_min + ((value - in_min) * (out_max - out_min)) / (in_max - in_min);

    if (out_min <= out_max) {
        if (result < out_min) {
            return out_min;
        }
        if (result > out_max) {
            return out_max;
        }
    } else {
        if (result > out_min) {
            return out_min;
        }
        if (result < out_max) {
            return out_max;
        }
    }
    return result;
}

double mapRangeDouble(double in_min, double in_max, double out_min, double out_max, double value) {
    if (in_min == in_max) {
        return out_min;
    }

    double result = out_min + ((value - in_min) * (out_max - out_min)) / (in_max - in_min);

    if (out_min <= out_max) {
        if (result < out_min) {
            return out_min;
        }
        if (result > out_max) {
            return out_max;
        }
    } else {
        if (result > out_min) {
            return out_min;
        }
        if (result < out_max) {
            return out_max;
        }
    }
    return result;
}

double mapRange(double in_min, double in_max, double out_min, double out_max, double value) {
    return mapRangeDouble(in_min, in_max, out_min, out_max, value);
}

uint16 adcReadSampled(uint8 channel, uint8 resolution, uint8 reference, uint8 samplesCount) {
    HalAdcSetReference(reference);
    uint32 samplesSum = 0;
    for (uint8 i = 0; i < samplesCount; i++) {
        samplesSum += HalAdcRead(channel, resolution);
    }
    return samplesSum /samplesCount;
}
