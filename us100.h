#ifndef US100_H
#define US100_H

#include "hal_types.h"

/*
 * US-100 ultrasonic sensor, UART mode (9600 8N1).
 *
 * Distance is reported in millimetres (valid range 20..4500 mm).
 * Temperature is reported in whole degrees Celsius (valid range -20..70 C).
 *
 * Request a measurement, wait for the sensor to respond, then read it.
 * Read functions return immediately with the INVALID sentinel when no complete
 * response is available yet.
 */
#define US100_INVALID_DISTANCE      ((uint16)0xFFFF)
#define US100_INVALID_TEMPERATURE   ((int16)0x8000)

#define US100_MIN_DISTANCE_MM       20
#define US100_MAX_DISTANCE_MM       4500
#define US100_MIN_TEMPERATURE_C     (-20)
#define US100_MAX_TEMPERATURE_C     70

extern void US100_RequestMeasureDistance(void);
extern void US100_RequestMeasureTemp(void);
extern uint16 US100_ReadDistance(void);
extern int16 US100_ReadTemp(void);

#endif //US100_H
