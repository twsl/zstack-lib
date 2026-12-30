#include "mhz19.h"
#include "Debug.h"
#include "OSAL.h"
#include "OnBoard.h"
#include "hal_led.h"
#include "hal_uart.h"

#ifndef CO2_UART_PORT
#define CO2_UART_PORT HAL_UART_PORT_1
#endif

#define MHZ19_RESPONSE_LENGTH 9

#define MHZ19_FUNCTION_CO2 0x86
#define MHZ19_FUNCTION_ABC 0x79

static void MHZ19_SetABC(bool isEnabled);
static void MHZ19_RequestMeasure(void);
static uint16 MHZ19_Read(void);

zclAirSensor_t MHZ19_dev = {&MHZ19_RequestMeasure, &MHZ19_Read, &MHZ19_SetABC};

static uint8 MHZ19_COMMAND_GET_PPM[] = {0xFF, 0x01, 0x86, 0x00, 0x00, 0x00, 0x00, 0x00, 0x79};
static uint8 MHZ19_COMMAND_ABC_ENABLE[] = {0xFF, 0x01, 0x79, 0xA0, 0x00, 0x00, 0x00, 0x00, 0xE6};
static uint8 MHZ19_COMMAND_ABC_DISABLE[] = {0xFF, 0x01, 0x79, 0x00, 0x00, 0x00, 0x00, 0x00, 0x86};

static void MHZ19_FlushUart(void) {
    uint8 discard[8];
    uint16 available;

    while ((available = Hal_UART_RxBufLen(CO2_UART_PORT)) > 0) {
        if (available > (uint16)sizeof(discard)) {
            available = (uint16)sizeof(discard);
        }
        if (HalUARTRead(CO2_UART_PORT, discard, available) == 0) {
            break;
        }
    }
}

static uint8 MHZ19_Checksum(const uint8 *frame) {
    uint8 sum = 0;
    uint8 i;

    for (i = 1; i < MHZ19_RESPONSE_LENGTH - 1; i++) {
        sum += frame[i];
    }
    return (uint8)(0xFF - sum + 1);
}

/*
 * Parse a complete 9-byte MH-Z19 response frame.
 * Returns CO2 ppm, AIR_QUALITY_ABC_RESPONSE for an ABC ACK, or
 * AIR_QUALITY_INVALID_RESPONSE if the frame is incomplete/invalid.
 */
uint16 MHZ19_ParseResponse(const uint8 *response, uint8 length) {
    if (response == NULL || length != MHZ19_RESPONSE_LENGTH) {
        return AIR_QUALITY_INVALID_RESPONSE;
    }
    if (response[0] != 0xFF) {
        return AIR_QUALITY_INVALID_RESPONSE;
    }
    if (response[MHZ19_RESPONSE_LENGTH - 1] != MHZ19_Checksum(response)) {
        return AIR_QUALITY_INVALID_RESPONSE;
    }

    if (response[1] == MHZ19_FUNCTION_CO2) {
        return (uint16)(((uint16)response[2] << 8) | response[3]);
    }
    if (response[1] == MHZ19_FUNCTION_ABC) {
        return AIR_QUALITY_ABC_RESPONSE;
    }
    return AIR_QUALITY_INVALID_RESPONSE;
}

/*
 * Coherent logging/reporting strategy shared with senseair.c:
 * - incomplete frames while polling are silent;
 * - a complete but invalid frame logs an error and flashes the LEDs;
 * - an ABC command ACK is logged without flashing;
 * - a valid measurement is logged with LREP.
 */
static void MHZ19_ReportResult(uint16 result) {
    if (result == AIR_QUALITY_INVALID_RESPONSE) {
        LREPMaster("MHZ19 Invalid response\r\n");
        HalLedSet(HAL_LED_ALL, HAL_LED_MODE_FLASH);
    } else if (result == AIR_QUALITY_ABC_RESPONSE) {
        LREPMaster("MHZ19 ABC acknowledged\r\n");
    } else {
        LREP("MHZ19 Received CO2=%d ppm\r\n", result);
    }
}

static void MHZ19_SetABC(bool isEnabled) {
    MHZ19_FlushUart();
    if (isEnabled) {
        HalUARTWrite(CO2_UART_PORT, MHZ19_COMMAND_ABC_ENABLE,
                     sizeof(MHZ19_COMMAND_ABC_ENABLE) / sizeof(MHZ19_COMMAND_ABC_ENABLE[0]));
    } else {
        HalUARTWrite(CO2_UART_PORT, MHZ19_COMMAND_ABC_DISABLE,
                     sizeof(MHZ19_COMMAND_ABC_DISABLE) / sizeof(MHZ19_COMMAND_ABC_DISABLE[0]));
    }
}

static void MHZ19_RequestMeasure(void) {
    MHZ19_FlushUart();
    HalUARTWrite(CO2_UART_PORT, MHZ19_COMMAND_GET_PPM,
                 sizeof(MHZ19_COMMAND_GET_PPM) / sizeof(MHZ19_COMMAND_GET_PPM[0]));
}

static uint16 MHZ19_Read(void) {
    uint8 response[MHZ19_RESPONSE_LENGTH];
    uint16 received;
    uint16 result;

    if (Hal_UART_RxBufLen(CO2_UART_PORT) < MHZ19_RESPONSE_LENGTH) {
        return AIR_QUALITY_INVALID_RESPONSE;
    }

    received = HalUARTRead(CO2_UART_PORT, response, (uint16)sizeof(response));
    if (received != MHZ19_RESPONSE_LENGTH) {
        return AIR_QUALITY_INVALID_RESPONSE;
    }

    result = MHZ19_ParseResponse(response, (uint8)received);
    MHZ19_ReportResult(result);
    return result;
}
