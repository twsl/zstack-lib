#include "senseair.h"
#include "Debug.h"
#include "OSAL.h"
#include "OnBoard.h"
#include "hal_led.h"
#include "hal_uart.h"

#ifndef CO2_UART_PORT
#define CO2_UART_PORT HAL_UART_PORT_1
#endif

#define SENSEAIR_RESPONSE_LENGTH 13
#define SENSEAIR_WRITE_RESPONSE_LENGTH 8
#define SENSEAIR_CO2_PAYLOAD_LENGTH 8

#define SENSEAIR_FUNCTION_READ_INPUT 0x04
#define SENSEAIR_FUNCTION_WRITE_REGISTER 0x06

#define SENSEAIR_ABC_REGISTER_HIGH 0x00
#define SENSEAIR_ABC_REGISTER_LOW 0x1F
#define SENSEAIR_ABC_ENABLE_VALUE_HIGH 0x00
#define SENSEAIR_ABC_ENABLE_VALUE_LOW 0xB4
#define SENSEAIR_ABC_DISABLE_VALUE_LOW 0x00

static void SenseAir_RequestMeasure(void);
static uint16 SenseAir_Read(void);
static void SenseAir_SetABC(bool isEnabled);

zclAirSensor_t sense_air_dev = {&SenseAir_RequestMeasure, &SenseAir_Read, &SenseAir_SetABC};

static uint8 readCO2[] = {0xFE, 0x04, 0x00, 0x00, 0x00, 0x04, 0xE5, 0xC6};
static uint8 disableABC[] = {0xFE, 0x06, 0x00, 0x1F, 0x00, 0x00, 0xAC, 0x03};
static uint8 enableABC[] = {0xFE, 0x06, 0x00, 0x1F, 0x00, 0xB4, 0xAC, 0x74};

static uint8 senseAirRxBuffer[SENSEAIR_RESPONSE_LENGTH];
static uint8 senseAirRxLength = 0;

/*
 * Coherent logging/reporting strategy shared with mhz19.c:
 * - incomplete frames while polling are silent;
 * - a complete but invalid frame logs an error and flashes the LEDs;
 * - an ABC command ACK is logged without flashing;
 * - a valid measurement is logged with LREP.
 */
static void SenseAir_ReportInvalidResponse(void) {
    LREPMaster("SenseAir Invalid response\r\n");
    HalLedSet(HAL_LED_ALL, HAL_LED_MODE_FLASH);
}

static void SenseAir_ReportResult(uint16 result) {
    if (result == AIR_QUALITY_INVALID_RESPONSE) {
        SenseAir_ReportInvalidResponse();
    } else if (result == AIR_QUALITY_ABC_RESPONSE) {
        LREPMaster("SenseAir ABC acknowledged\r\n");
    } else {
        const uint16 status = (uint16)(((uint16)senseAirRxBuffer[3] << 8) | senseAirRxBuffer[4]);
        LREP("SenseAir Received CO2=%d ppm Status=0x%X\r\n", result, status);
    }
}

/* Drop stale bytes so a late ACK or response cannot be mistaken for a new frame. */
static void SenseAir_FlushUart(void) {
    uint8 discard[8];
    uint16 available;

    senseAirRxLength = 0;
    while ((available = Hal_UART_RxBufLen(CO2_UART_PORT)) > 0) {
        if (available > (uint16)sizeof(discard)) {
            available = (uint16)sizeof(discard);
        }
        if (HalUARTRead(CO2_UART_PORT, discard, available) == 0) {
            break;
        }
    }
}

/* Return the expected frame length once the function byte is known. */
static uint8 SenseAir_ExpectedFrameLength(void) {
    if (senseAirRxLength < 2) {
        return 1;
    }
    if (senseAirRxBuffer[0] != 0xFE) {
        return 0;
    }
    if (senseAirRxBuffer[1] == SENSEAIR_FUNCTION_WRITE_REGISTER) {
        return SENSEAIR_WRITE_RESPONSE_LENGTH;
    }
    if (senseAirRxBuffer[1] == SENSEAIR_FUNCTION_READ_INPUT) {
        return SENSEAIR_RESPONSE_LENGTH;
    }
    return 0;
}

/* Standard Modbus RTU CRC-16 (poly 0xA001, initial value 0xFFFF). */
static uint16 SenseAir_CRC16(const uint8 *data, uint8 length) {
    uint16 crc = 0xFFFF;

    while (length--) {
        uint8 bit;
        crc ^= *data++;
        for (bit = 0; bit < 8; bit++) {
            if (crc & 0x0001) {
                crc = (uint16)((crc >> 1) ^ 0xA001);
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

/*
 * Parse a complete SenseAir S8 Modbus response frame.
 * Returns CO2 ppm, AIR_QUALITY_ABC_RESPONSE for an ABC write ACK, or
 * AIR_QUALITY_INVALID_RESPONSE if the frame is incomplete/invalid.
 */
uint16 SenseAir_ParseResponse(const uint8 *response, uint8 length) {
    uint16 receivedCRC;

    if (response == NULL || length < 5) {
        return AIR_QUALITY_INVALID_RESPONSE;
    }
    if (response[0] != 0xFE) {
        return AIR_QUALITY_INVALID_RESPONSE;
    }

    receivedCRC = (uint16)(((uint16)response[length - 1] << 8) | response[length - 2]);
    if (SenseAir_CRC16(response, (uint8)(length - 2)) != receivedCRC) {
        return AIR_QUALITY_INVALID_RESPONSE;
    }

    if (response[1] == SENSEAIR_FUNCTION_READ_INPUT) {
        const uint8 payloadLength = response[2];

        if (length != SENSEAIR_RESPONSE_LENGTH ||
            payloadLength != SENSEAIR_CO2_PAYLOAD_LENGTH) {
            return AIR_QUALITY_INVALID_RESPONSE;
        }

        /* IR4 (Space CO2) is the last 16-bit register in the payload. */
        return (uint16)(((uint16)response[payloadLength + 1] << 8) | response[payloadLength + 2]);
    }

    if (response[1] == SENSEAIR_FUNCTION_WRITE_REGISTER) {
        if (length != SENSEAIR_WRITE_RESPONSE_LENGTH ||
            response[2] != SENSEAIR_ABC_REGISTER_HIGH ||
            response[3] != SENSEAIR_ABC_REGISTER_LOW ||
            response[4] != SENSEAIR_ABC_ENABLE_VALUE_HIGH ||
            (response[5] != SENSEAIR_ABC_ENABLE_VALUE_LOW &&
             response[5] != SENSEAIR_ABC_DISABLE_VALUE_LOW)) {
            return AIR_QUALITY_INVALID_RESPONSE;
        }
        return AIR_QUALITY_ABC_RESPONSE;
    }

    return AIR_QUALITY_INVALID_RESPONSE;
}

static void SenseAir_SetABC(bool isEnabled) {
    SenseAir_FlushUart();
    if (isEnabled) {
        HalUARTWrite(CO2_UART_PORT, enableABC, sizeof(enableABC) / sizeof(enableABC[0]));
    } else {
        HalUARTWrite(CO2_UART_PORT, disableABC, sizeof(disableABC) / sizeof(disableABC[0]));
    }
}

static void SenseAir_RequestMeasure(void) {
    SenseAir_FlushUart();
    HalUARTWrite(CO2_UART_PORT, readCO2, sizeof(readCO2) / sizeof(readCO2[0]));
}

static uint16 SenseAir_Read(void) {
    uint16 available = Hal_UART_RxBufLen(CO2_UART_PORT);

    while (available > 0) {
        uint8 expected = SenseAir_ExpectedFrameLength();
        uint16 toRead;
        uint16 received;
        uint16 result;

        if (expected == 0) {
            SenseAir_FlushUart();
            SenseAir_ReportInvalidResponse();
            return AIR_QUALITY_INVALID_RESPONSE;
        }

        if (expected == 1) {
            toRead = 1;
        } else {
            toRead = (uint16)(expected - senseAirRxLength);
        }
        if (toRead > available) {
            toRead = available;
        }

        received = HalUARTRead(CO2_UART_PORT, &senseAirRxBuffer[senseAirRxLength], toRead);
        if (received == 0) {
            break;
        }
        senseAirRxLength += (uint8)received;

        expected = SenseAir_ExpectedFrameLength();
        if (expected == 0) {
            SenseAir_FlushUart();
            SenseAir_ReportInvalidResponse();
            return AIR_QUALITY_INVALID_RESPONSE;
        }
        if (expected > 1 && senseAirRxLength == expected) {
            result = SenseAir_ParseResponse(senseAirRxBuffer, senseAirRxLength);
            senseAirRxLength = 0;
            SenseAir_ReportResult(result);
            return result;
        }
        available = Hal_UART_RxBufLen(CO2_UART_PORT);
    }
    return AIR_QUALITY_INVALID_RESPONSE;
}
