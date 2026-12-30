#include "ds18b20.h"
#include "hal_mcu.h"

/* DS18B20 function commands */
#define DS18B20_CMD_SKIP_ROM 0xCC
#define DS18B20_CMD_CONVERT_T 0x44
#define DS18B20_CMD_READ_SCRATCHPAD 0xBE
#define DS18B20_CMD_WRITE_SCRATCHPAD 0x4E

/* Scratchpad layout (9 bytes) */
#define DS18B20_SCRATCHPAD_SIZE 9
#define DS18B20_SCRATCHPAD_TEMP_LSB 0
#define DS18B20_SCRATCHPAD_TEMP_MSB 1
#define DS18B20_SCRATCHPAD_ALARM_HIGH 2
#define DS18B20_SCRATCHPAD_ALARM_LOW 3
#define DS18B20_SCRATCHPAD_CONFIG 4
#define DS18B20_SCRATCHPAD_CRC 8

/* Device resolution: configuration register value (R1:R0 in bits 6:5, bits 4:0 = 1) */
#define DS18B20_TEMP_9_BIT 0x1F  //  9 bit, 0.5 degC
#define DS18B20_TEMP_10_BIT 0x3F // 10 bit, 0.25 degC
#define DS18B20_TEMP_11_BIT 0x5F // 11 bit, 0.125 degC
#define DS18B20_TEMP_12_BIT 0x7F // 12 bit, 0.0625 degC

#ifndef DS18B20_RESOLUTION
#define DS18B20_RESOLUTION DS18B20_TEMP_10_BIT
#endif

/* Configuration register fields */
#define DS18B20_CONFIG_RESOLUTION_SHIFT 5
#define DS18B20_CONFIG_RESOLUTION_MASK 0x03
#define DS18B20_CONFIG_FIXED_BITS_MASK 0x9F
#define DS18B20_CONFIG_FIXED_BITS_VALUE 0x1F

/*
 * Temperature scratchpad format: signed Q12.4 fixed point.
 * One raw LSB is 1/16 degC, so raw-to-centidegree conversion is:
 * centidegC = raw * 100 / 16.
 */
#define DS18B20_TEMP_FRACTION_BITS 4
#define DS18B20_TEMP_RAW_PER_DEGC ((int32)1 << DS18B20_TEMP_FRACTION_BITS) // 16 raw counts / degC
#define DS18B20_TEMP_CENTIDEG_PER_DEGC 100

/* Power-on scratchpad value is 85.0 degC (85 * 16 = 0x0550). */
#define DS18B20_POWER_ON_TEMP_C 85
#define DS18B20_POWER_ON_RAW ((uint16)(DS18B20_POWER_ON_TEMP_C * DS18B20_TEMP_RAW_PER_DEGC))

/*
 * In 9/10/11-bit modes the lowest 3/2/1 bits of the temperature register are
 * undefined and must be cleared before interpreting the signed value.
 */
#define DS18B20_MAX_UNDEFINED_BITS 3
#define DS18B20_UNDEFINED_BITS_MASK(resolution) \
    ((uint8)((1U << (DS18B20_MAX_UNDEFINED_BITS - (resolution))) - 1U))

/* Alarm thresholds written to scratchpad (unused, kept in a valid range) */
#define DS18B20_ALARM_HIGH_C 100
#define DS18B20_ALARM_LOW_C 0

/* Dallas/Maxim CRC-8: x^8 + x^5 + x^4 + 1, reflected polynomial 0x8C */
#define DS18B20_CRC8_POLYNOMIAL 0x8C
#define DS18B20_BITS_PER_BYTE 8

/* Conversion timing (ms) */
#define DS18B20_CONVERSION_MAX_MS 750 // 12-bit worst case
#define DS18B20_CONVERSION_MARGIN_MS 150
#define DS18B20_CONVERSION_TIMEOUT_MS (DS18B20_CONVERSION_MAX_MS + DS18B20_CONVERSION_MARGIN_MS)
#define DS18B20_POLL_INTERVAL_MS 10

/* 1-Wire timing in microseconds */
#define DS18B20_US_PER_MS 1000
#define DS18B20_RESET_LOW_US 500          // reset pulse low, min 480 us
#define DS18B20_PRESENCE_WAIT_US 70       // sample presence within 60..240 us after release
#define DS18B20_RESET_IDLE_US 500         // idle high before next command
#define DS18B20_WRITE_1_LOW_US 8          // write-1 low time, 1..15 us
#define DS18B20_WRITE_0_LOW_US 80         // write-0 low time, 60..120 us
#define DS18B20_WRITE_1_SLOT_REST_US 80   // complete ~88 us write-1 slot
#define DS18B20_WRITE_0_SLOT_REST_US 2    // bus high before next slot
#define DS18B20_READ_LOW_US 2             // start read slot
#define DS18B20_READ_SAMPLE_US 6          // sample ~11.4 us after falling edge (call overhead included), limit 15 us
#define DS18B20_READ_REST_US 60           // finish ~75 us read slot

static __near_func void _delay_us(uint16);
static void _delay_ms(uint16);
static void ds18b20_send(uint8);
static uint8 ds18b20_read(void);
static void ds18b20_send_byte(uint8);
static uint8 ds18b20_read_byte(void);
static uint8 ds18b20_reset(void);
static void ds18b20_groundPins(void);
static uint8 ds18b20_setResolution(uint8 resolution);
static uint8 ds18b20_crc8(const uint8 *data, uint8 len);
static uint16 ds18b20_rawTemperature(const uint8 *scratchpad);
static int16 ds18b20_convertTemperature(const uint8 *scratchpad);
static int16 ds18b20_measure(void);

/* CC2530 at 32 MHz: 29 single-cycle NOPs plus DJNZ Rn (3 cycles) = 1 us per
 * iteration. Keep the inner counter in an 8-bit register.
 * Note: call setup and loop overhead add ~1.5 us per call, so short delays are
 * longer than their nominal value. Keep that in mind when tuning slot timings. */
#if HAL_CPU_CLOCK_MHZ != 32
#error DS18B20 timing requires a 32 MHz CC2530
#endif
#define NOP4() asm("NOP"); asm("NOP"); asm("NOP"); asm("NOP")
static __near_func void _delay_us(uint16 microSecs) {
    while (microSecs) {
        uint8 count = microSecs > 255 ? 255 : (uint8)microSecs;
        microSecs -= count;
        do {
            NOP4(); NOP4(); NOP4(); NOP4();
            NOP4(); NOP4(); NOP4(); asm("NOP");
        } while (--count);
    }
}
#undef NOP4

static void _delay_ms(uint16 milliSecs) {
    while (milliSecs--) {
        _delay_us(DS18B20_US_PER_MS);
    }
}

/*
 * 1-Wire time slots are only tens of microseconds long. An interrupt (radio,
 * sleep timer, ...) inside a slot stretches it and corrupts the bit, so every
 * slot runs with interrupts disabled. The longest critical section is ~90us.
 */

// Sends one bit to bus
static void ds18b20_send(uint8 bit) {
    halIntState_t intState;
    HAL_ENTER_CRITICAL_SECTION(intState);
    TSENS_SBIT = 0;
    TSENS_DIR |= TSENS_BV; // drive low
    if (bit != 0)
        _delay_us(DS18B20_WRITE_1_LOW_US);
    else
        _delay_us(DS18B20_WRITE_0_LOW_US);
    TSENS_DIR &= ~TSENS_BV; // release to pull-up
    HAL_EXIT_CRITICAL_SECTION(intState);
    if (bit != 0)
        _delay_us(DS18B20_WRITE_1_SLOT_REST_US);
    else
        _delay_us(DS18B20_WRITE_0_SLOT_REST_US);
}

// Reads one bit from bus
static uint8 ds18b20_read(void) {
    halIntState_t intState;
    HAL_ENTER_CRITICAL_SECTION(intState);
    TSENS_SBIT = 0;
    TSENS_DIR |= TSENS_BV; // drive low
    _delay_us(DS18B20_READ_LOW_US);
    TSENS_DIR &= ~TSENS_BV; // input
    _delay_us(DS18B20_READ_SAMPLE_US);
    uint8 i = TSENS_SBIT;
    HAL_EXIT_CRITICAL_SECTION(intState);
    _delay_us(DS18B20_READ_REST_US);
    return i;
}

// Sends one byte to bus
static void ds18b20_send_byte(uint8 data) {
    uint8 i;
    for (i = 0; i < DS18B20_BITS_PER_BYTE; i++) {
        ds18b20_send((data >> i) & 0x01);
    }
}

// Reads one byte from bus
static uint8 ds18b20_read_byte(void) {
    uint8 i;
    uint8 data = 0;
    for (i = 0; i < DS18B20_BITS_PER_BYTE; i++) {
        if (ds18b20_read()) {
            data |= 0x01 << i;
        }
    }
    return (data);
}

// Sends reset pulse, returns TRUE if a device answered with a presence pulse
static uint8 ds18b20_reset(void) {
    halIntState_t intState;
    TSENS_SBIT = 0;
    TSENS_DIR |= TSENS_BV; // drive low
    _delay_us(DS18B20_RESET_LOW_US);
    HAL_ENTER_CRITICAL_SECTION(intState);
    TSENS_DIR &= ~TSENS_BV; // input
    _delay_us(DS18B20_PRESENCE_WAIT_US);
    uint8 presence = (TSENS_SBIT == 0);
    HAL_EXIT_CRITICAL_SECTION(intState);
    _delay_us(DS18B20_RESET_IDLE_US);
    return presence;
}

static void ds18b20_groundPins(void) {
    TSENS_DIR &= ~TSENS_BV; // input
}

static uint8 ds18b20_setResolution(uint8 resolution) {
    if (!ds18b20_reset()) {
        return FALSE;
    }
    ds18b20_send_byte(DS18B20_CMD_SKIP_ROM);
    ds18b20_send_byte(DS18B20_CMD_WRITE_SCRATCHPAD);
    // Scratchpad bytes 2 and 3 are TH (high) then TL (low) alarm limits.
    ds18b20_send_byte(DS18B20_ALARM_HIGH_C);
    ds18b20_send_byte(DS18B20_ALARM_LOW_C);
    ds18b20_send_byte(resolution);
    return ds18b20_reset();
}

// Dallas/Maxim CRC-8 (polynomial x^8 + x^5 + x^4 + 1, reflected 0x8C)
static uint8 ds18b20_crc8(const uint8 *data, uint8 len) {
    uint8 crc = 0;
    while (len--) {
        uint8 inbyte = *data++;
        uint8 i;
        for (i = DS18B20_BITS_PER_BYTE; i; i--) {
            uint8 mix = (crc ^ inbyte) & 0x01;
            crc >>= 1;
            if (mix) {
                crc ^= DS18B20_CRC8_POLYNOMIAL;
            }
            inbyte >>= 1;
        }
    }
    return crc;
}

/*
 * Returns scratchpad bytes 0/1 as a signed 16-bit Q12.4 raw value.
 * Resolution is read back from the configuration register (byte 4) and the
 * undefined low bits of the temperature register are cleared.
 */
static uint16 ds18b20_rawTemperature(const uint8 *scratchpad) {
    uint8 resolution = (scratchpad[DS18B20_SCRATCHPAD_CONFIG] >> DS18B20_CONFIG_RESOLUTION_SHIFT) &
                       DS18B20_CONFIG_RESOLUTION_MASK;
    uint8 undefinedBits = DS18B20_UNDEFINED_BITS_MASK(resolution);
    return ((uint16)scratchpad[DS18B20_SCRATCHPAD_TEMP_MSB] << 8) |
           (uint8)(scratchpad[DS18B20_SCRATCHPAD_TEMP_LSB] & (uint8)~undefinedBits);
}

static int16 ds18b20_convertTemperature(const uint8 *scratchpad) {
    int16 raw = (int16)ds18b20_rawTemperature(scratchpad);
    if (raw < -55 * 16 || raw > 125 * 16) {
        return DS18B20_INVALID_TEMPERATURE;
    }
    // Scratchpad raw value is Q12.4 (1/16 degC); ZCL uses 0.01 degC units.
    return (int16)(((int32)raw * DS18B20_TEMP_CENTIDEG_PER_DEGC) / DS18B20_TEMP_RAW_PER_DEGC);
}

static int16 ds18b20_measure(void) {
    uint8 scratchpad[DS18B20_SCRATCHPAD_SIZE];
    uint16 waited = 0;
    uint8 ready = 0;
    uint8 busy;
    uint8 i;

    if (!ds18b20_setResolution(DS18B20_RESOLUTION)) {
        // no presence pulse, no sensor
        return DS18B20_INVALID_TEMPERATURE;
    }
    ds18b20_send_byte(DS18B20_CMD_SKIP_ROM);
    ds18b20_send_byte(DS18B20_CMD_CONVERT_T);

    // The sensor answers read slots with 0 while converting and 1 when done.
    busy = !ds18b20_read();
    while (waited < DS18B20_CONVERSION_TIMEOUT_MS) {
        _delay_ms(DS18B20_POLL_INTERVAL_MS);
        waited += DS18B20_POLL_INTERVAL_MS;
        if (ds18b20_read()) {
            ready = 1;
            break;
        }
        busy = TRUE;
    }
    if (!ready) {
        return DS18B20_INVALID_TEMPERATURE;
    }

    if (!ds18b20_reset()) {
        return DS18B20_INVALID_TEMPERATURE;
    }
    ds18b20_send_byte(DS18B20_CMD_SKIP_ROM);
    ds18b20_send_byte(DS18B20_CMD_READ_SCRATCHPAD);
    for (i = 0; i < DS18B20_SCRATCHPAD_SIZE; i++) {
        scratchpad[i] = ds18b20_read_byte();
    }
    ds18b20_reset();

    // Configuration bit 7 is zero and bits 4:0 are ones.
    // This also rejects an all-zero scratchpad (bus stuck low), which has a valid CRC.
    if ((scratchpad[DS18B20_SCRATCHPAD_CONFIG] & DS18B20_CONFIG_FIXED_BITS_MASK) !=
        DS18B20_CONFIG_FIXED_BITS_VALUE) {
        return DS18B20_INVALID_TEMPERATURE;
    }
    if (ds18b20_crc8(scratchpad, DS18B20_SCRATCHPAD_SIZE - 1) != scratchpad[DS18B20_SCRATCHPAD_CRC]) {
        return DS18B20_INVALID_TEMPERATURE;
    }
    if (!busy && ds18b20_rawTemperature(scratchpad) == DS18B20_POWER_ON_RAW) {
        // Accept 85 C only after observing conversion in progress.
        return DS18B20_INVALID_TEMPERATURE;
    }
    return ds18b20_convertTemperature(scratchpad);
}

int16 readTemperature(void) {
    int16 temperature = ds18b20_measure();
    if (temperature == DS18B20_INVALID_TEMPERATURE) {
        // one retry, e.g. after a CRC error or the power-up value
        temperature = ds18b20_measure();
    }
    ds18b20_groundPins();
    return temperature;
}
