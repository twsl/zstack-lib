#ifndef UTILS_H
#define UTILS_H

/*
 * Map value from [in_min, in_max] to [out_min, out_max] and clamp the result
 * to the output range. Reversed input or output ranges are supported.
 * If in_min == in_max, out_min is returned.
 *
 * mapRangeInt uses int32 arithmetic; use mapRangeDouble when the
 * value * out_span intermediate could exceed int32 range.
 */
extern int32 mapRangeInt(int32 in_min, int32 in_max, int32 out_min, int32 out_max, int32 value);
extern float mapRangeFloat(float in_min, float in_max, float out_min, float out_max, float value);
extern double mapRangeDouble(double in_min, double in_max, double out_min, double out_max, double value);

/* Backwards-compatible double version. */
extern double mapRange(double in_min, double in_max, double out_min, double out_max, double value);

/*
 * Generic dispatch for C11 compilers: selects the float, double, or integer
 * implementation from the common type of the arguments.
 * Older compilers fall back to the double mapRange() function above.
 */
#if !defined(__cplusplus) && defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
#define mapRange(in_min, in_max, out_min, out_max, value) \
    _Generic(((in_min) + (in_max) + (out_min) + (out_max) + (value)), \
        float: mapRangeFloat, \
        double: mapRangeDouble, \
        default: mapRangeInt \
    )((in_min), (in_max), (out_min), (out_max), (value))
#endif

extern uint16 adcReadSampled(uint8 channel, uint8 resolution, uint8 reference, uint8 samplesCount);


#undef P
#undef DIR
#define DIR DIR
#undef SEL
#define SEL SEL

// General I/O definitions
#define IO_GIO 0 // General purpose I/O
#define IO_PER 1 // Peripheral function
#define IO_IN 0  // Input pin
#define IO_OUT 1 // Output pin
#define IO_PUD 0 // Pullup/pulldn input
#define IO_TRI 1 // Tri-state input
#define IO_PUP 0 // Pull-up input pin
#define IO_PDN 1 // Pull-down input pin

/* I/O PORT CONFIGURATION */
#define CAT1(x, y) x##y       // Concatenates 2 strings
#define CAT2(x, y) CAT1(x, y) // Forces evaluation of CAT1

// OCM port I/O defintions
// Paste INP directly because comdef.h defines it as an empty annotation.
#define IO_INP_REG_(port) P##port##INP
#define IO_INP_REG(port) IO_INP_REG_(port)
#define PNAME(y, z) CAT2(P, CAT2(y, z))
// Builds I/O bit name: BNAME(1,2) ==> P1_2
#define BNAME(port, pin) CAT2(CAT2(P, port), CAT2(_, pin))


#define IO_DIR_PORT_PIN(port, pin, dir)                                                                                                    \
    {                                                                                                                                      \
        if (dir == IO_OUT)                                                                                                                 \
            PNAME(port, DIR) |= (1 << (pin));                                                                                              \
        else                                                                                                                               \
            PNAME(port, DIR) &= ~(1 << (pin));                                                                                             \
    }



#define IO_FUNC_PORT_PIN(port, pin, func)                                                                                                  \
    {                                                                                                                                      \
        if (port < 2) {                                                                                                                    \
            if (func == IO_PER)                                                                                                            \
                PNAME(port, SEL) |= (1 << (pin));                                                                                          \
            else                                                                                                                           \
                PNAME(port, SEL) &= ~(1 << (pin));                                                                                         \
        } else {                                                                                                                           \
            if (func == IO_PER)                                                                                                            \
                P2SEL |= (1 << (pin >> 1));                                                                                                \
            else                                                                                                                           \
                P2SEL &= ~(1 << (pin >> 1));                                                                                               \
        }                                                                                                                                  \
    }

#define IO_IMODE_PORT_PIN(port, pin, mode)                                                                                                 \
    {                                                                                                                                      \
        if (mode == IO_TRI)                                                                                                                \
            IO_INP_REG(port) |= (1 << (pin));                                                                                              \
        else                                                                                                                               \
            IO_INP_REG(port) &= ~(1 << (pin));                                                                                             \
    }

#define IO_PUD_PORT(port, dir)                                                                                                             \
    {                                                                                                                                      \
        if (dir == IO_PDN)                                                                                                                 \
            P2INP |= (1 << (port + 5));                                                                                                    \
        else                                                                                                                               \
            P2INP &= ~(1 << (port + 5));                                                                                                   \
    }
#endif