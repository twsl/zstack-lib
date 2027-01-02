#ifndef commissioning_h
#define commissioning_h

#define APP_COMMISSIONING_CLOCK_DOWN_POLING_RATE_EVT  0x0001
#define APP_COMMISSIONING_END_DEVICE_REJOIN_EVT       0x0002

/*
 * Application-level rejoin retry policy for the BDB parent-lost recovery path.
 * This is independent of Z-Stack's REJOIN_BACKOFF / REJOIN_SCAN, which control
 * the ZDO resume state machine and are not used by this path.
 *
 * With a 10 s start delay and 20 retries, the 1.2x backoff ramps the retry
 * spacing from 12 s to about 6.4 min (about 37 min in total), then the device
 * falls back to retrying once every 15 minutes while orphaned. The 15 minute
 * steady-state interval is an application choice: it is infrequent enough to
 * keep battery drain low, yet still gives a bounded recovery time. It matches
 * the numeric default of Z-Stack's REJOIN_BACKOFF / REJOIN_SCAN (also 15 min)
 * only as a conservative reference, not as a shared mechanism.
 */
#define APP_COMMISSIONING_END_DEVICE_REJOIN_STEADY_DELAY ((uint32)900000) // 15 minutes = 15 * 60 * 1000
#define APP_COMMISSIONING_END_DEVICE_REJOIN_START_DELAY 10 * 1000 // 10 seconds
/*
 * 1.2x exponential backoff as integer arithmetic: delay = delay * 6 / 5.
 * The CC2530 (8051) target has no FPU, so floating point would pull in
 * IAR soft-float library routines, increasing flash/RAM use and stack
 * depth for no benefit on a millisecond retry timer. Integer math is also
 * deterministic. Multiplying before dividing keeps precision; it cannot
 * overflow because delay stays below the steady retry interval (900000 ms),
 * so delay * 6 <= 5,400,000 < UINT32_MAX. Truncation of the ms result is acceptable.
 */
#define APP_COMMISSIONING_END_DEVICE_REJOIN_BACKOFF_NUM 6
#define APP_COMMISSIONING_END_DEVICE_REJOIN_BACKOFF_DEN 5
#define APP_COMMISSIONING_END_DEVICE_REJOIN_TRIES 20
// How long the device polls fast, so that it can be reached, before it sleeps
#ifndef APP_COMMISSIONING_PAIRING_FAST_POLL_TIME
#define APP_COMMISSIONING_PAIRING_FAST_POLL_TIME ((uint32)60000) // 60 seconds, after joining a new network
#endif
#ifndef APP_COMMISSIONING_CONNECT_FAST_POLL_TIME
#define APP_COMMISSIONING_CONNECT_FAST_POLL_TIME ((uint32)10000) // 10 seconds, after a restart or rejoin
#endif
#ifndef APP_COMMISSIONING_KEY_FAST_POLL_TIME
#define APP_COMMISSIONING_KEY_FAST_POLL_TIME ((uint32)10000) // 10 seconds
#endif




extern void zclCommissioning_Init(uint8 task_id);
extern uint16 zclCommissioning_event_loop(uint8 task_id, uint16 events);
extern void zclCommissioning_Sleep( uint8 allow );
extern void zclCommissioning_HandleKeys(uint8 portAndAction, uint8 keyCode);

#endif