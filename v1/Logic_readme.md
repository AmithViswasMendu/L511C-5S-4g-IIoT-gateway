# L511 MQTT-to-Modbus RTU Gateway — Program Flow

## 1. Initialization — `user_app_init()`

The application performs the initial hardware and task configuration.

1. `gpio_config()` — Configures the required GPIO pins.
    
2. `uart_config()` — Configures the UART interface used for Modbus RTU communication.
    
3. Task creation — Creates the `app_open_task` task.
    
4. Initialization task ends — Control is transferred to the newly created task for the main application workflow.
    

## 2. Main Application Task — `app_open_task()`

The newly created task initializes network connectivity and MQTT communication, then continuously processes queued Modbus requests.

### 2.1 Network Initialization — `app_network_init()`

1. `ol_wait_network_regist()` — Waits for the cellular modem to register with the mobile network.
    
2. Data call initialization — Establishes the packet data connection to obtain network connectivity.
    

### 2.2 MQTT Initialization — `app_mqtt_init()`

1. **MQTT client lease:** Acquires an MQTT client instance.
    
2. **Connection configuration:** Sets the broker host, port, client ID, username, and password.
    
3. **MQTT connection:** Connects the client to the MQTT broker.
    
4. **Topic subscription:** Subscribes to the configured topic using the required QoS level and registers `mqtt_message_callback()` to handle incoming messages.
    

## 3. MQTT Message Reception — `mqtt_message_callback()`

When a message arrives on the subscribed topic, the MQTT callback receives the client and message data.

### Relevant MQTT message structures

```
typedef struct mqtt_message {
    mqtt_qos_t qos;
    uint8_t retained;
    uint8_t dup;
    uint16_t id;
    size_t payloadlen;
    void *payload;
} mqtt_message_t;

typedef struct message_data {
    char topic_name[128];
    mqtt_message_t *message;
} message_data_t;
```

The callback accesses the message payload and its length through the message structure.

### Payload processing

1. Receives the MQTT message and accesses its payload.
    
2. Checks whether the payload satisfies the application's preliminary validity requirements.
    
3. Calls `modbus_queue_push_payload(payload, payload_len)`.
    
4. The queue function extracts the 4-byte packet ID and the Modbus RTU frame.
    
5. Stores the packet ID, frame length, and frame bytes in a `modbus_queued_request_t` entry.
    

The callback queues the request rather than performing the complete Modbus transaction itself. This separates MQTT message reception from UART request processing.

## 4. Modbus Request Queue

### Queue data structure

```
typedef struct {
    uint32_t packet_id;
    size_t frame_len;
    uint8_t frame[MODBUS_FRAME_MAX];
} modbus_queued_request_t;
```

The queue is an array of eight structures:

```
modbus_queued_request_t modbus_request_queue[MODBUS_QUEUE_DEPTH];
```

Configuration:

- `MODBUS_QUEUE_DEPTH = 8`
    
- `MODBUS_FRAME_MAX = 256` bytes
    
- Packet ID = 4 bytes in the incoming MQTT payload
    
- Each queue entry stores the packet ID, frame length, and up to 256 bytes of Modbus RTU frame data.
    

On a 32-bit target, assuming a 4-byte `size_t` and no additional padding, each entry occupies approximately 264 bytes, and the eight entries occupy approximately 2,112 bytes.

### 4.1 Queue insertion — `modbus_queue_push_payload()`

1. Validates the payload pointer and payload length.
    
2. Extracts the 4-byte packet ID.
    
3. Determines the Modbus frame length by excluding the packet ID.
    
4. Checks whether the queue is full using the head and tail counters.
    
5. Calculates the insertion slot:
    
    `slot = head % MODBUS_QUEUE_DEPTH`
    
6. Copies the packet ID, frame length, and Modbus frame into the selected array entry.
    
7. Increments `head` to publish the newly queued request.
    

**Important:** The modulo operation selects a physical array slot; it does not by itself prevent overwriting an unprocessed request. The queue-full check must succeed before the slot is written.

For example, if `head = 9` and the depth is 8:

`slot = 9 % 8 = 1`

Slot 1 is safe to reuse only if the queue-full check confirms that it no longer contains an unprocessed request.

### 4.2 Queue removal — `modbus_queue_pop()`

After initialization, `app_open_task()` enters a continuous processing loop.

1. Calls `modbus_queue_pop(&request)`.
    
2. Checks whether the queue contains a pending request.
    
3. Calculates the removal slot:
    
    `slot = tail % MODBUS_QUEUE_DEPTH`
    
4. Copies the queued structure into the caller-provided `request` variable.
    
5. Increments `tail` to mark the entry as consumed.
    
6. If the queue is empty, the task waits briefly before trying again.
    

This allows the MQTT callback to enqueue new requests while the application task processes previously queued requests.

## 5. Modbus Request Processing — `modbus_process_queued_request()`

Once a request is dequeued, it is processed through the Modbus RTU transaction pipeline.

### 5.1 CRC validation

```
modbus_validate_crc(request->frame, request->frame_len);
```

Validates the Modbus RTU frame's CRC according to the library's implementation. An invalid frame should be rejected before transmission.

### 5.2 Expected response-length calculation

```
modbus_expected_response_length(
    request->frame,
    request->frame_len,
    &expected_response_len,
    &quantity);
```

Determines the expected length of a normal response based on the request's function code and requested quantity.

The resulting `expected_response_len` is passed to the UART transaction function to determine when the expected response length has been collected.

### 5.3 UART transaction — `modbus_run_transaction()`

```
modbus_run_transaction(
    request->frame,
    request->frame_len,
    expected_response_len);
```

1. Clears stale UART data where possible.
    
2. Transmits the Modbus RTU request using `ol_Uart_Write()`.
    
3. Receives response bytes using `ol_Uart_Read()`.
    
4. Accumulates the received bytes in the response buffer.
    
5. Detects a potential Modbus exception response and adjusts the target response length.
    
6. Returns success when the target length is reached, or an error for conditions such as buffer overflow or timeout.
    

This function collects the response; full response validation is performed by the response parser.

### 5.4 Modbus response parsing and validation

```
modbus_parse_response(
    request->frame,
    request->frame_len,
    modbus_response,
    modbus_response_len,
    register_values,
    sizeof(register_values) / sizeof(register_values[0]),
    bit_values,
    sizeof(bit_values) / sizeof(bit_values[0]),
    &modbus_exception_code);
```

The parser checks the response against the original request and, according to the library's implementation:

- Validates the response structure and its correspondence to the request.
    
- Processes normal responses and Modbus exception responses.
    
- Extracts register values into `register_values`.
    
- Extracts bit values into `bit_values`.
    
- Reports the Modbus exception code through `modbus_exception_code`.
    

The array capacities are passed as element counts rather than byte counts:

- `sizeof(register_values) / sizeof(register_values[0])` gives the number of register elements.
    
- `sizeof(bit_values) / sizeof(bit_values[0])` gives the number of bit elements.
    

## 6. MQTT Response Publication — `mqtt_publish_modbus_response()`

After the response has been collected and successfully processed, the application publishes the result through MQTT.

```
mqtt_publish_modbus_response(
    mqtt_client,
    request->packet_id,
    modbus_response,
    modbus_response_len);
```

The publication function uses the original packet ID to associate the Modbus response with the corresponding MQTT request.

The outgoing payload contains the packet ID followed by the Modbus RTU response bytes, according to the application's configured payload format.

## 7. Overall Execution Flow

```
user_app_init()
    |
    +-- GPIO configuration
    |
    +-- UART configuration
    |
    +-- Create app_open_task
            |
            +-- app_network_init()
            |       |
            |       +-- Wait for network registration
            |       +-- Establish data call
            |
            +-- app_mqtt_init()
            |       |
            |       +-- Lease MQTT client
            |       +-- Configure broker and credentials
            |       +-- Connect to broker
            |       +-- Subscribe and register callback
            |
            +-- mqtt_message_callback()
            |       |
            |       +-- Receive MQTT payload
            |       +-- Extract packet ID and Modbus frame
            |       +-- modbus_queue_push_payload()
            |
            +-- Continuous queue-processing loop
                    |
                    +-- modbus_queue_pop()
                    |
                    +-- modbus_process_queued_request()
                            |
                            +-- Validate request CRC
                            +-- Calculate expected response length
                            +-- Transmit request over UART
                            +-- Receive response
                            +-- Parse and validate response
                            +-- Publish response through MQTT
```

**Architecture summary:** The application separates network/MQTT reception from Modbus RTU execution using a bounded queue. The MQTT callback enqueues requests, while `app_open_task()` removes them, performs the UART transaction, parses the result, and publishes the response using the original packet ID.