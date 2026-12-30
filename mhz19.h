#ifndef mhz19_h
#define mhz19_h
#include "air_quality.h"

extern zclAirSensor_t MHZ19_dev;

/*
 * Parse a complete 9-byte response frame.
 * Returned values use the same sentinels as zclAirSensor_t.Read().
 */
extern uint16 MHZ19_ParseResponse(const uint8 *response, uint8 length);

#endif //mhz19_h
