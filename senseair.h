#ifndef SENSEAIR_H
#define SENSEAIR_H

#include "air_quality.h"

extern zclAirSensor_t sense_air_dev;

/*
 * Parse a complete response frame returned by the sensor.
 * Returned values use the same sentinels as zclAirSensor_t.Read().
 */
extern uint16 SenseAir_ParseResponse(const uint8 *response, uint8 length);
#endif //SENSEAIR_H
