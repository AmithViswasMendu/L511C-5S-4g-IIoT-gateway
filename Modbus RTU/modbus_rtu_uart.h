#ifndef MODBUS_RTU_UART_H
#define MODBUS_RTU_UART_H

/*
 * Portable Modbus RTU receive-frame assembler.
 *
 * This module does not call a UART SDK. The platform adapter supplies each
 * received byte with a monotonic timestamp in microseconds and calls poll()
 * when time advances, including while no bytes arrive.
 */

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MODBUS_RTU_UART_MAX_FRAME_SIZE 256U

typedef enum
{
    MODBUS_RTU_UART_OK = 0,
    MODBUS_RTU_UART_ERR_NULL = -1,
    MODBUS_RTU_UART_ERR_TIMING = -2
} modbus_rtu_uart_status_t;

typedef enum
{
    MODBUS_RTU_UART_IDLE = 0,
    MODBUS_RTU_UART_RECEIVING,
    MODBUS_RTU_UART_DISCARDING
} modbus_rtu_uart_state_t;

typedef enum
{
    MODBUS_RTU_UART_EVENT_FRAME = 0,
    MODBUS_RTU_UART_EVENT_BAD_GAP,
    MODBUS_RTU_UART_EVENT_OVERFLOW
} modbus_rtu_uart_event_t;

/*
 * Called synchronously when a complete frame is detected.
 * frame points to internal storage and is valid only until the callback
 * returns. Copy it if it must be retained.
 */
typedef void (*modbus_rtu_uart_frame_callback_t)(
    void *context,
    const uint8_t *frame,
    size_t frame_length);

typedef void (*modbus_rtu_uart_event_callback_t)(
    void *context,
    modbus_rtu_uart_event_t event);

typedef struct
{
    uint32_t t1_5_us;
    uint32_t t3_5_us;
} modbus_rtu_uart_timing_t;

typedef struct
{
    uint8_t buffer[MODBUS_RTU_UART_MAX_FRAME_SIZE];
    size_t length;
    uint32_t last_byte_time_us;
    modbus_rtu_uart_timing_t timing;
    modbus_rtu_uart_state_t state;
    modbus_rtu_uart_frame_callback_t frame_callback;
    modbus_rtu_uart_event_callback_t event_callback;
    void *callback_context;
    uint8_t has_last_byte_time;
} modbus_rtu_uart_t;

/*
 * timing values must be calculated for the configured UART format/baud rate.
 * Callbacks may be NULL. Returns MODBUS_RTU_UART_OK on success.
 */
int modbus_rtu_uart_init(
    modbus_rtu_uart_t *receiver,
    const modbus_rtu_uart_timing_t *timing,
    modbus_rtu_uart_frame_callback_t frame_callback,
    modbus_rtu_uart_event_callback_t event_callback,
    void *callback_context);

/*
 * Feed one received byte and its monotonic timestamp (microseconds).
 * Unsigned timestamp subtraction permits uint32_t timer wraparound, provided
 * the actual elapsed interval is less than 2^32 microseconds.
 */
int modbus_rtu_uart_push_byte(
    modbus_rtu_uart_t *receiver,
    uint8_t byte,
    uint32_t timestamp_us);

/*
 * Call with the current monotonic timestamp even when no byte arrives.
 * A receiving frame is emitted after t3.5 silence. A discarded frame returns
 * to idle after t3.5 silence.
 */
int modbus_rtu_uart_poll(
    modbus_rtu_uart_t *receiver,
    uint32_t now_us);

/* Reset buffered/state information without changing timing or callbacks. */
int modbus_rtu_uart_reset(modbus_rtu_uart_t *receiver);

#ifdef __cplusplus
}
#endif

#endif /* MODBUS_RTU_UART_H */
