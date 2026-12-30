#ifndef AIR_QUALITY_H
#define AIR_QUALITY_H

#include "hal_types.h"

/*
 * Sentinel values returned by zclAirSensor_t.Read().
 * Valid CO2 measurements are well below these values.
 *
 * AIR_QUALITY_ABC_RESPONSE is returned when Read() consumes the ACK frame of
 * an ABC command (SetABC) instead of a measurement response.
 */
#define AIR_QUALITY_INVALID_RESPONSE ((uint16)0xFFFF)
#define AIR_QUALITY_ABC_RESPONSE     ((uint16)0xFFF0)

typedef void (*request_measure_t)(void);
typedef uint16 (*read_t)(void);
typedef void (*set_ABC_t)(bool isEnabled);

typedef struct {
  request_measure_t RequestMeasure;
  read_t Read;
  set_ABC_t SetABC;
} zclAirSensor_t;

#endif //AIR_QUALITY_H
