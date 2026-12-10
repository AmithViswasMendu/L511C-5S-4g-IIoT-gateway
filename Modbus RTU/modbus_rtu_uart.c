#include "modbus_rtu_uart.h"

static void notify_event(
    modbus_rtu_uart_t *receiver,
    modbus_rtu_uart_event_t event)
{
    if (receiver->event_callback != NULL)
    {
        receiver->event_callback(receiver->callback_context, event);
    }
}

static void emit_frame(modbus_rtu_uart_t *receiver)
{
    if ((receiver->length > 0U) && (receiver->frame_callback != NULL))
    {
        receiver->frame_callback(
            receiver->callback_context,
            receiver->buffer,
            receiver->length);
    }

    receiver->length = 0U;
    receiver->state = MODBUS_RTU_UART_IDLE;
}

static void start_frame(
    modbus_rtu_uart_t *receiver,
    uint8_t byte,
    uint32_t timestamp_us)
{
    receiver->buffer[0] = byte;
    receiver->length = 1U;
    receiver->last_byte_time_us = timestamp_us;
    receiver->has_last_byte_time = 1U;
    receiver->state = MODBUS_RTU_UART_RECEIVING;
}

int modbus_rtu_uart_init(
    modbus_rtu_uart_t *receiver,
    const modbus_rtu_uart_timing_t *timing,
    modbus_rtu_uart_frame_callback_t frame_callback,
    modbus_rtu_uart_event_callback_t event_callback,
    void *callback_context)
{
    if ((receiver == NULL) || (timing == NULL))
    {
        return MODBUS_RTU_UART_ERR_NULL;
    }

    if ((timing->t1_5_us == 0U) ||
        (timing->t3_5_us <= timing->t1_5_us))
    {
        return MODBUS_RTU_UART_ERR_TIMING;
    }

    receiver->length = 0U;
    receiver->last_byte_time_us = 0U;
    receiver->timing = *timing;
    receiver->state = MODBUS_RTU_UART_IDLE;
    receiver->frame_callback = frame_callback;
    receiver->event_callback = event_callback;
    receiver->callback_context = callback_context;
    receiver->has_last_byte_time = 0U;

    return MODBUS_RTU_UART_OK;
}

int modbus_rtu_uart_push_byte(
    modbus_rtu_uart_t *receiver,
    uint8_t byte,
    uint32_t timestamp_us)
{
    uint32_t gap_us;

    if (receiver == NULL)
    {
        return MODBUS_RTU_UART_ERR_NULL;
    }

    if (receiver->state == MODBUS_RTU_UART_IDLE)
    {
        start_frame(receiver, byte, timestamp_us);
        return MODBUS_RTU_UART_OK;
    }

    /* All non-idle states have a valid last-byte timestamp. */
    gap_us = (uint32_t)(timestamp_us - receiver->last_byte_time_us);

    if (gap_us >= receiver->timing.t3_5_us)
    {
        /*
         * Silence ended the previous candidate. Emit it if it was valid as
         * far as timing/size are concerned, then begin a new candidate with
         * this byte. CRC and Modbus PDU validation happen in upper layers.
         */
        if (receiver->state == MODBUS_RTU_UART_RECEIVING)
        {
            emit_frame(receiver);
        }
        else
        {
            receiver->length = 0U;
            receiver->state = MODBUS_RTU_UART_IDLE;
        }

        start_frame(receiver, byte, timestamp_us);
        return MODBUS_RTU_UART_OK;
    }

    if (receiver->state == MODBUS_RTU_UART_DISCARDING)
    {
        receiver->last_byte_time_us = timestamp_us;
        return MODBUS_RTU_UART_OK;
    }

    if (gap_us > receiver->timing.t1_5_us)
    {
        receiver->length = 0U;
        receiver->state = MODBUS_RTU_UART_DISCARDING;
        receiver->last_byte_time_us = timestamp_us;
        notify_event(receiver, MODBUS_RTU_UART_EVENT_BAD_GAP);
        return MODBUS_RTU_UART_OK;
    }

    if (receiver->length >= MODBUS_RTU_UART_MAX_FRAME_SIZE)
    {
        receiver->length = 0U;
        receiver->state = MODBUS_RTU_UART_DISCARDING;
        receiver->last_byte_time_us = timestamp_us;
        notify_event(receiver, MODBUS_RTU_UART_EVENT_OVERFLOW);
        return MODBUS_RTU_UART_OK;
    }

    receiver->buffer[receiver->length] = byte;
    receiver->length++;
    receiver->last_byte_time_us = timestamp_us;

    return MODBUS_RTU_UART_OK;
}

int modbus_rtu_uart_poll(
    modbus_rtu_uart_t *receiver,
    uint32_t now_us)
{
    uint32_t silence_us;

    if (receiver == NULL)
    {
        return MODBUS_RTU_UART_ERR_NULL;
    }

    if ((receiver->state == MODBUS_RTU_UART_IDLE) ||
        (receiver->has_last_byte_time == 0U))
    {
        return MODBUS_RTU_UART_OK;
    }

    silence_us = (uint32_t)(now_us - receiver->last_byte_time_us);

    if (silence_us < receiver->timing.t3_5_us)
    {
        return MODBUS_RTU_UART_OK;
    }

    if (receiver->state == MODBUS_RTU_UART_RECEIVING)
    {
        emit_frame(receiver);
    }
    else
    {
        receiver->length = 0U;
        receiver->state = MODBUS_RTU_UART_IDLE;
    }

    receiver->has_last_byte_time = 0U;
    return MODBUS_RTU_UART_OK;
}

int modbus_rtu_uart_reset(modbus_rtu_uart_t *receiver)
{
    if (receiver == NULL)
    {
        return MODBUS_RTU_UART_ERR_NULL;
    }

    receiver->length = 0U;
    receiver->last_byte_time_us = 0U;
    receiver->state = MODBUS_RTU_UART_IDLE;
    receiver->has_last_byte_time = 0U;

    return MODBUS_RTU_UART_OK;
}
