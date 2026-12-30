#include "us100.h"
#include "Debug.h"
#include "hal_uart.h"

#ifndef US100_UART_PORT
#define US100_UART_PORT HAL_UART_PORT_0
#endif

#define US100_COMMAND_DISTANCE 0x55
#define US100_COMMAND_TEMPERATURE 0x50
#define US100_TEMPERATURE_OFFSET 45

static void US100_FlushUart(void) {
    uint8 discard[8];
    uint16 available;

    while ((available = Hal_UART_RxBufLen(US100_UART_PORT)) > 0) {
        if (available > (uint16)sizeof(discard)) {
            available = (uint16)sizeof(discard);
        }
        if (HalUARTRead(US100_UART_PORT, discard, available) == 0) {
            break;
        }
    }
}

static void US100_SendCommand(uint8 command) {
    US100_FlushUart();
    HalUARTWrite(US100_UART_PORT, &command, 1);
}

void US100_RequestMeasureDistance(void) {
    US100_SendCommand(US100_COMMAND_DISTANCE);
}

void US100_RequestMeasureTemp(void) {
    US100_SendCommand(US100_COMMAND_TEMPERATURE);
}

uint16 US100_ReadDistance(void) {
    uint8 response[2];
    uint16 distance;

    if (Hal_UART_RxBufLen(US100_UART_PORT) < (uint16)sizeof(response)) {
        return US100_INVALID_DISTANCE;
    }
    if (HalUARTRead(US100_UART_PORT, response, (uint16)sizeof(response)) !=
        (uint16)sizeof(response)) {
        return US100_INVALID_DISTANCE;
    }

    distance = (uint16)(((uint16)response[0] << 8) | response[1]);
    if (distance < US100_MIN_DISTANCE_MM || distance > US100_MAX_DISTANCE_MM) {
        return US100_INVALID_DISTANCE;
    }

    LREP("US100 distance=%d mm\r\n", distance);
    return distance;
}

int16 US100_ReadTemp(void) {
    uint8 response;
    int16 temperature;

    if (Hal_UART_RxBufLen(US100_UART_PORT) < 1) {
        return US100_INVALID_TEMPERATURE;
    }
    if (HalUARTRead(US100_UART_PORT, &response, 1) != 1) {
        return US100_INVALID_TEMPERATURE;
    }

    temperature = (int16)response - US100_TEMPERATURE_OFFSET;
    if (temperature < US100_MIN_TEMPERATURE_C || temperature > US100_MAX_TEMPERATURE_C) {
        return US100_INVALID_TEMPERATURE;
    }

    LREP("US100 temperature=%d C\r\n", temperature);
    return temperature;
}
