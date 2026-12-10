# Modbus RTU Master Library — API Documentation

## 1. Overview

`modbus_rtu.c` implements the Modbus RTU master-side request-building and response-processing functions.

The library provides:

- Modbus RTU request construction for Function Codes `0x01`, `0x02`, `0x03`, `0x04`, `0x05`, `0x06`, `0x0F`, and `0x10`.
    
- CRC-16/MODBUS calculation, appending, and validation.
    
- Request-frame validation.
    
- Expected normal response-length calculation.
    
- Response validation and parsing.
    
- Validation of function codes, quantities, address ranges, response lengths, and write-response echoes.
    

The library constructs and parses Modbus frames. UART transmission, UART reception, frame timing, and transaction timeouts must be handled by the platform or transaction layer.

## 2. Modbus Configuration and Standard Limits

The following constants are defined in `modbus_rtu.h`.

|Constant|Value|Purpose|
|---|---|---|
|`MODBUS_MIN_SLAVE_ADDRESS`|1|Minimum standard unicast slave address|
|`MODBUS_MAX_SLAVE_ADDRESS`|247|Maximum standard unicast slave address|
|`MODBUS_BROADCAST_ADDRESS`|0|Broadcast address|
|`MODBUS_MAX_READ_BITS`|2000|Maximum coils or discrete inputs read per request|
|`MODBUS_MAX_WRITE_BITS`|1968|Maximum coils written per request|
|`MODBUS_MAX_READ_REGISTERS`|125|Maximum registers read per request|
|`MODBUS_MAX_WRITE_REGISTERS`|123|Maximum registers written per request|

### 2.1 Why are there maximum quantity limits?

Modbus RTU has a maximum Application Data Unit (ADU) size of 256 bytes. The ADU contains the slave address, the Protocol Data Unit (PDU), and the two CRC bytes.

For these functions, the library's standard quantity limits also constrain the amount of data that fits in a valid Modbus request or response.

**Reading coils and discrete inputs — maximum 2000 bits**

Each bit represents one coil or discrete input. Eight bits are packed into one byte.

The number of data bytes is calculated as:

`data_bytes = (quantity + 7) / 8`

Integer division is used. Adding 7 rounds a positive quantity up to the next whole byte when necessary.

For 2000 bits:

`data_bytes = (2000 + 7) / 8 = 250 bytes`

The normal response length is:

`response_length = 5 + data_bytes`

Therefore:

`response_length = 5 + 250 = 255 bytes`

The five additional bytes are the slave address, function code, byte-count field, and two CRC bytes.

**Writing coils — maximum 1968 bits**

The number of bytes required to encode 1968 coils is:

`data_bytes = (1968 + 7) / 8 = 246 bytes`

The request length is:

`request_length = 9 + data_bytes = 255 bytes`

The nine additional bytes account for the slave address, function code, starting address, quantity, byte count, and CRC.

**Reading registers — maximum 125 registers**

Each Modbus register contains 16 bits, or two bytes.

`data_bytes = quantity * 2`

For 125 registers:

`data_bytes = 125 * 2 = 250 bytes`

The normal response length is:

`response_length = 5 + 250 = 255 bytes`

**Writing registers — maximum 123 registers**

Each register requires two data bytes.

`data_bytes = quantity * 2`

For 123 registers:

`data_bytes = 123 * 2 = 246 bytes`

The request length is:

`request_length = 9 + 246 = 255 bytes`

These are the standard quantity limits used by this library. Do not increase them simply because a parameter is declared as `uint16_t`.

## 3. Slave Address and Function Code

### Slave address

The request builder accepts a slave address in a `uint8_t`.

- `1–247`: Standard unicast slave addresses.
    
- `0`: Broadcast address, permitted by this library for write requests.
    
- `248–255`: Not valid standard Modbus slave addresses.
    

A `uint8_t` can represent values from `0` to `255`, but the data type's range is not the same as the protocol's permitted address range.

Broadcast requests do not normally receive a response. Do not wait for a response to a broadcast transaction.

### Supported function codes

|Function code|Constant|Operation|
|---|---|---|
|`0x01`|`MODBUS_FC_READ_COILS`|Read coils|
|`0x02`|`MODBUS_FC_READ_DISCRETE_INPUTS`|Read discrete inputs|
|`0x03`|`MODBUS_FC_READ_HOLDING_REGS`|Read holding registers|
|`0x04`|`MODBUS_FC_READ_INPUT_REGS`|Read input registers|
|`0x05`|`MODBUS_FC_WRITE_SINGLE_COIL`|Write one coil|
|`0x06`|`MODBUS_FC_WRITE_SINGLE_REG`|Write one holding register|
|`0x0F`|`MODBUS_FC_WRITE_MULTIPLE_COILS`|Write multiple coils|
|`0x10`|`MODBUS_FC_WRITE_MULTIPLE_REGS`|Write multiple holding registers|

## 4. Buffer Size and Return Values

The request builders write the complete request, including CRC, into the supplied `frame` buffer.

Example:

```
uint8_t modbus_req[8];

int result = modbus_build_read_coils(
    1U, 0U, 8U,
    modbus_req, sizeof(modbus_req));
```

Use `sizeof(modbus_req)` at the call site to pass the actual array capacity.

**Important:** Inside a function, a parameter declared as `uint8_t *frame` is a pointer, not an array whose full size can be recovered using `sizeof(frame)`. Always pass the capacity separately.

For request builders:

- A non-negative return value is the total frame length, including CRC.
    
- `-1` generally indicates invalid arguments, address, quantity, or data.
    
- `-2` indicates insufficient frame capacity in the relevant builders.
    

Always check the return value before transmitting the frame.

## 5. Request-Building Functions

### 5.1 `modbus_build_read_request()` — Internal helper

```
static int modbus_build_read_request(
    uint8_t slave,
    uint8_t function,
    uint16_t start,
    uint16_t quantity,
    uint16_t maximum,
    uint8_t *frame,
    size_t capacity);
```

This internal function constructs standard eight-byte requests for Function Codes `0x01` to `0x04`. The public read functions call it with the appropriate function code and maximum quantity.

|Parameter|Direction|Meaning and limits|
|---|---|---|
|`slave`|Input|Slave address: `1–247` for reads|
|`function`|Input|Function code identifying the read operation|
|`start`|Input|Starting zero-based protocol address: `0–65535`|
|`quantity`|Input|Number of consecutive bits or registers to read; must be nonzero and within the selected maximum|
|`maximum`|Input|Maximum quantity permitted for that operation|
|`frame`|Output|Buffer receiving the eight-byte request|
|`capacity`|Input|Available buffer capacity; must be at least 8 bytes|

The helper checks the pointer, slave address, quantity, address range, and capacity. It then writes the address and quantity in big-endian order and appends the CRC.

The valid address range check is:

`quantity <= 65536 - start`

This prevents a request from extending beyond address `65535`. For example, starting at address `65530`, a quantity of 6 is valid, while a quantity of 7 is invalid.

The `maximum` parameter is supplied internally by the public functions; application code does not need to pass it.

### 5.2 `modbus_build_read_coils()`

```
int modbus_build_read_coils(
    uint8_t slave,
    uint16_t start,
    uint16_t quantity,
    uint8_t *frame,
    size_t capacity);
```

Reads one or more coils using Function Code `0x01`.

|Parameter|Direction|Description|
|---|---|---|
|`slave`|Input|Standard slave address, `1–247`|
|`start`|Input|Starting coil address, `0–65535`|
|`quantity`|Input|Number of coils, `1–2000`|
|`frame`|Output|Request buffer; at least 8 bytes|
|`capacity`|Input|Actual available buffer size|

The function calls the internal helper with `MODBUS_FC_READ_COILS` and `MODBUS_MAX_READ_BITS`.

The request itself is always 8 bytes, regardless of the number of coils requested. The returned response contains the packed coil data.

Example:

```
uint8_t request[8];

int length = modbus_build_read_coils(
    1U, 0U, 16U, request, sizeof(request));
```

This requests 16 coils starting at address 0.

### 5.3 `modbus_build_read_discrete_inputs()`

```
int modbus_build_read_discrete_inputs(
    uint8_t slave,
    uint16_t start,
    uint16_t quantity,
    uint8_t *frame,
    size_t capacity);
```

Reads one or more discrete inputs using Function Code `0x02`.

- `slave`: Input; `1–247`.
    
- `start`: Input; starting address, `0–65535`.
    
- `quantity`: Input; `1–2000`.
    
- `frame`: Output; request buffer of at least 8 bytes.
    
- `capacity`: Input; available buffer size.
    

The function calls `modbus_build_read_request()` with `MODBUS_FC_READ_DISCRETE_INPUTS` and `MODBUS_MAX_READ_BITS`.

The request length is always 8 bytes.

### 5.4 `modbus_build_read_holding_registers()`

```
int modbus_build_read_holding_registers(
    uint8_t slave,
    uint16_t start,
    uint16_t quantity,
    uint8_t *frame,
    size_t capacity);
```

Reads one or more holding registers using Function Code `0x03`.

- `slave`: Input; `1–247`.
    
- `start`: Input; starting register address, `0–65535`.
    
- `quantity`: Input; `1–125`.
    
- `frame`: Output; request buffer of at least 8 bytes.
    
- `capacity`: Input; available buffer size.
    

The function calls the internal helper with `MODBUS_FC_READ_HOLDING_REGS` and `MODBUS_MAX_READ_REGISTERS`.

Each returned register is 16 bits. The response parser converts the high byte and low byte into a `uint16_t` value.

### 5.5 `modbus_build_read_input_registers()`

```
int modbus_build_read_input_registers(
    uint8_t slave,
    uint16_t start,
    uint16_t quantity,
    uint8_t *frame,
    size_t capacity);
```

Reads one or more input registers using Function Code `0x04`.

- `slave`: Input; `1–247`.
    
- `start`: Input; starting register address, `0–65535`.
    
- `quantity`: Input; `1–125`.
    
- `frame`: Output; request buffer of at least 8 bytes.
    
- `capacity`: Input; available buffer size.
    

The function calls the internal helper with `MODBUS_FC_READ_INPUT_REGS` and `MODBUS_MAX_READ_REGISTERS`.

The request length is always 8 bytes.

### 5.6 `modbus_build_single_write()` — Internal helper

```
static int modbus_build_single_write(
    uint8_t slave,
    uint8_t function,
    uint16_t address,
    uint16_t value,
    uint8_t *frame,
    size_t capacity);
```

This helper constructs eight-byte requests for Function Codes `0x05` and `0x06`.

|Parameter|Direction|Meaning|
|---|---|---|
|`slave`|Input|Slave address `0–247`; 0 is broadcast|
|`function`|Input|Single-coil or single-register write function|
|`address`|Input|Target address, `0–65535`|
|`value`|Input|Value encoded into the request|
|`frame`|Output|Request buffer|
|`capacity`|Input|Must be at least 8 bytes|

The helper encodes the address and value in big-endian order, appends the CRC, and returns the total frame length.

### 5.7 `modbus_build_write_single_coil()`

```
int modbus_build_write_single_coil(
    uint8_t slave,
    uint16_t address,
    uint8_t on,
    uint8_t *frame,
    size_t capacity);
```

Writes one coil using Function Code `0x05`.

- `slave`: Input; `0–247`.
    
- `address`: Input; coil address, `0–65535`.
    
- `on`: Input; `0` means OFF and `1` means ON. Other values are rejected.
    
- `frame`: Output; request buffer.
    
- `capacity`: Input; at least 8 bytes.
    

Modbus encodes the coil value as follows:

|Application value|Wire value|
|---|---|
|`on = 0`|`0x0000`|
|`on = 1`|`0xFF00`|

The function returns the result of the internal single-write builder.

### 5.8 `modbus_build_write_single_register()`

```
int modbus_build_write_single_register(
    uint8_t slave,
    uint16_t address,
    uint16_t value,
    uint8_t *frame,
    size_t capacity);
```

Writes one **holding register** using Function Code `0x06`.

- `slave`: Input; `0–247`.
    
- `address`: Input; register address, `0–65535`.
    
- `value`: Input; 16-bit value, `0–65535`.
    
- `frame`: Output; request buffer.
    
- `capacity`: Input; at least 8 bytes.
    

The request length is 8 bytes, including CRC. The value is encoded high byte first.

### 5.9 `modbus_build_write_multiple_coils()`

```
int modbus_build_write_multiple_coils(
    uint8_t slave,
    uint16_t start,
    uint16_t quantity,
    const uint8_t *packed_coils,
    size_t packed_length,
    uint8_t *frame,
    size_t capacity);
```

Writes multiple coils using Function Code `0x0F`.

|Parameter|Direction|Meaning and limits|
|---|---|---|
|`slave`|Input|Address `0–247`|
|`start`|Input|Starting coil address, `0–65535`|
|`quantity`|Input|Number of coils, `1–1968`|
|`packed_coils`|Input|Array containing packed coil values|
|`packed_length`|Input|Must equal the number of data bytes|
|`frame`|Output|Buffer receiving the complete request|
|`capacity`|Input|Must hold the entire request, including CRC|

The number of packed data bytes is:

`byte_count = (quantity + 7) / 8`

The total request length is:

`request_length = 9 + byte_count`

For example, writing 10 coils requires:

`byte_count = (10 + 7) / 8 = 2 bytes`

`request_length = 9 + 2 = 11 bytes`

Coils are packed least-significant-bit first: bit 0 of the first byte represents the first coil.

For example, ON, OFF, ON, ON is represented by `0x0D`.

If the last data byte contains unused high bits, those bits must be zero. The function rejects invalid padding, an incorrect `packed_length`, an invalid quantity, or insufficient capacity.

### 5.10 `modbus_build_write_multiple_registers()`

```
int modbus_build_write_multiple_registers(
    uint8_t slave,
    uint16_t start,
    uint16_t quantity,
    const uint16_t *values,
    uint8_t *frame,
    size_t capacity);
```

Writes multiple holding registers using Function Code `0x10`.

- `slave`: Input; `0–247`.
    
- `start`: Input; starting register address, `0–65535`.
    
- `quantity`: Input; `1–123`.
    
- `values`: Input; array containing one `uint16_t` value per register.
    
- `frame`: Output; request buffer.
    
- `capacity`: Input; available buffer size.
    

The number of data bytes is:

`byte_count = quantity * 2`

The total request length is:

`request_length = 9 + byte_count`

For 123 registers:

`byte_count = 123 * 2 = 246 bytes`

`request_length = 9 + 246 = 255 bytes`

Each register is encoded high byte first. The `values` array must contain at least `quantity` elements.

## 6. CRC Functions

### 6.1 `modbus_crc16()`

```
int modbus_crc16(
    const uint8_t *data,
    size_t length,
    uint16_t *crc_out);
```

Calculates CRC-16/MODBUS over the supplied bytes.

|Parameter|Direction|Meaning|
|---|---|---|
|`data`|Input|Pointer to bytes to process|
|`length`|Input|Number of bytes; must be greater than zero|
|`crc_out`|Output|Pointer to the calculated 16-bit CRC|

The implementation uses:

- Initial CRC: `0xFFFF`
    
- Polynomial: `0xA001`
    
- Processing: Each byte is processed bit by bit.
    
- Return: `0` on success, `-1` for invalid arguments.
    

This function calculates the CRC only. It does not append CRC bytes to the frame.

### 6.2 `modbus_append_crc()`

```
int modbus_append_crc(
    uint8_t *frame,
    size_t length,
    size_t capacity);
```

Calculates the CRC over the existing frame bytes and appends the two CRC bytes.

- `frame`: Input/output; contains the frame and receives the CRC.
    
- `length`: Input; number of bytes before the CRC.
    
- `capacity`: Input; total available buffer capacity.
    

The capacity must satisfy:

`capacity >= length + 2`

The CRC is transmitted low byte first, followed by high byte.

Returns the total frame length, including CRC, or `-1` if the arguments are invalid or the buffer has insufficient capacity.

### 6.3 `modbus_validate_crc()`

```
int modbus_validate_crc(
    const uint8_t *frame,
    size_t frame_len);
```

Validates the CRC in a complete received frame.

- `frame`: Input; complete frame including its CRC.
    
- `frame_len`: Input; total frame length, at least 4 bytes.
    

The function calculates the CRC over all bytes except the final two, reconstructs the received CRC using low-byte-first ordering, and compares both values.

Returns:

- `0`: CRC valid.
    
- `-1`: Invalid pointer or frame too short.
    
- `-2`: CRC mismatch.
    

## 7. Request Validation

### `modbus_validate_request()`

```
int modbus_validate_request(
    const uint8_t *frame,
    size_t frame_len);
```

Validates a complete Modbus request before it is used for processing or response parsing.

- `frame`: Input; complete request including CRC.
    
- `frame_len`: Input; request length, between 8 and 256 bytes in this implementation.
    

The function checks:

1. Pointer and frame length.
    
2. CRC validity.
    
3. Slave address not greater than 247.
    
4. Supported function code.
    
5. Function-specific frame length.
    
6. Quantity limits and address ranges.
    
7. Byte count for multiple-write functions.
    
8. Zero padding in the final packed coil byte.
    

Return values:

|Return|Meaning|
|---|---|
|`0`|Valid request|
|`-1`|Invalid pointer or frame length|
|`-2`|Invalid CRC|
|`-3`|Invalid slave address|
|`-4`|Invalid function or frame structure|
|`-5`|Invalid quantity, address range, or data|

This function validates the request structure; it does not transmit the request or verify that a remote slave exists.

## 8. Expected Response-Length Calculation

### `modbus_expected_response_length()`

```
int modbus_expected_response_length(
    const uint8_t *request,
    size_t request_len,
    size_t *expected_len,
    uint16_t *quantity_out);
```

Calculates the expected length of a **normal response** based on the validated request. It is useful when receiving a response over UART and deciding when the expected number of bytes has arrived.

|Parameter|Direction|Meaning|
|---|---|---|
|`request`|Input|Complete request frame, including CRC|
|`request_len`|Input|Request length|
|`expected_len`|Output|Expected normal response length, in bytes|
|`quantity_out`|Output|Requested quantity; single-write functions return 1|

For read-coil and read-discrete-input responses:

`expected_len = 5 + ((quantity + 7) / 8)`

For read-register responses:

`expected_len = 5 + (2 * quantity)`

For single-write and multiple-write normal responses:

`expected_len = 8`

Exception responses are handled separately by the transaction layer and have a length of 5 bytes.

Return values:

- `0`: Success.
    
- `-1`: Invalid arguments or incomplete request.
    
- `-2`: Invalid request frame.
    
- `-3`: Unsupported function code.
    

The caller must still handle UART timeouts, incomplete reception, excess bytes, and CRC errors.

## 9. Response Parsing

### `modbus_parse_response()`

```
int modbus_parse_response(
    const uint8_t *request,
    size_t request_len,
    const uint8_t *response,
    size_t response_len,
    uint16_t *register_values,
    size_t register_capacity,
    uint8_t *bit_values,
    size_t bit_capacity,
    uint8_t *exception_code);
```

Validates and parses a received response against its original request.

|Parameter|Direction|Meaning|
|---|---|---|
|`request`|Input|Original complete request, including CRC|
|`request_len`|Input|Original request length|
|`response`|Input|Complete received response, including CRC|
|`response_len`|Input|Received response length|
|`register_values`|Output|Decoded register values for Function Codes `0x03` and `0x04`|
|`register_capacity`|Input|Number of `uint16_t` elements available in `register_values`|
|`bit_values`|Output|Decoded bit values for Function Codes `0x01` and `0x02`|
|`bit_capacity`|Input|Number of `uint8_t` elements available in `bit_values`|
|`exception_code`|Output|Receives the server's exception code, if present; may be `NULL`|

### Processing performed

1. Initializes `exception_code` to zero when the pointer is provided.
    
2. Validates the original request.
    
3. Rejects broadcast requests because they should not produce a response.
    
4. Checks the response length and CRC.
    
5. Checks that the response slave address matches the request.
    
6. Checks the function code, including the exception-response function code.
    
7. Checks the expected response length and byte count.
    
8. Checks output-buffer capacity before writing decoded values.
    
9. Decodes bit or register values, or validates the echoed fields for write responses.
    

For read responses, the caller must supply an output buffer with enough elements for the requested quantity. The unused output buffer may be `NULL` for functions that do not require it.

For coil and discrete-input reads, each decoded bit is stored as one `uint8_t`: `0` for OFF and `1` for ON.

For register reads, each decoded register is stored as a `uint16_t`, reconstructed from the high byte followed by the low byte.

For single-write responses, the function checks that the response echoes the requested address and value. For multiple-write responses, it checks the starting address and quantity.

### Return values

|Return|Meaning|
|---|---|
|`0`|Valid normal response|
|`1`|Valid Modbus exception response|
|`-1`|Invalid request or unsupported function|
|`-2`|Response CRC or length validation failure|
|`-3`|Slave address or function mismatch|
|`-4`|Malformed response|
|`-5`|Write-response echo mismatch|
|`-6`|Insufficient output-buffer capacity|
|`-7`|Broadcast request; no response expected|

A return value of `1` means that the response is a valid Modbus exception response, not a successful normal transaction. Inspect `exception_code` to determine the reported exception.

## 10. Frame-Length Reference

The following sizes include the two CRC bytes.

|Function|Request length|Normal response length|
|---|---|---|
|`0x01` Read Coils|8 bytes|`5 + ceil(quantity / 8)`|
|`0x02` Read Discrete Inputs|8 bytes|`5 + ceil(quantity / 8)`|
|`0x03` Read Holding Registers|8 bytes|`5 + 2 × quantity`|
|`0x04` Read Input Registers|8 bytes|`5 + 2 × quantity`|
|`0x05` Write Single Coil|8 bytes|8 bytes|
|`0x06` Write Single Register|8 bytes|8 bytes|
|`0x0F` Write Multiple Coils|`9 + ceil(quantity / 8)`|8 bytes|
|`0x10` Write Multiple Registers|`9 + 2 × quantity`|8 bytes|

Exception responses are 5 bytes. Broadcast writes normally have no response.

## 11. Example: Build a Request and Parse Its Response

```
#include "modbus_rtu.h"
#include <stdint.h>
#include <stdio.h>

int main(void)
{
    uint8_t request[8];
    uint16_t registers[10];
    uint8_t exception_code = 0U;

    int request_len;
    int response_status;

    /* Read 2 holding registers from slave 1, starting at address 0. */
    request_len = modbus_build_read_holding_registers(
        1U,
        0U,
        2U,
        request,
        sizeof(request));

    if (request_len < 0)
    {
        printf("Request construction failed: %d\n", request_len);
        return 1;
    }

    /*
     * Transmit request[0..request_len-1] using the platform UART.
     * Receive the complete response into a separate response buffer.
     *
     * After reception, call modbus_parse_response() with the actual
     * response buffer and received response length.
     */

    (void)registers;
    (void)exception_code;
    (void)response_status;

    printf("Request constructed: %d bytes\n", request_len);

    return 0;
}
```

The example demonstrates request construction only. A complete transaction also requires UART transmission, response reception, timeout handling, and response parsing.

## 12. Implementation Notes

- Addresses are zero-based protocol addresses. Address 0 means the first address in the relevant Modbus table.
    
- Function Code `0x06` writes a holding register; it does not write an input register.
    
- A successful request-builder return value confirms that the frame was constructed, not that the remote device received or accepted it.
    
- CRC validation confirms frame integrity, not that the response is semantically correct; the response parser performs additional checks.
    
- UART framing and Modbus RTU inter-frame timing must be implemented in the UART/transaction layer. A valid CRC alone does not establish a valid RTU frame boundary.
    
- The static helper functions are internal to `modbus_rtu.c`; application code should call the public functions declared in `modbus_rtu.h`.
    
- `modbus_rtu_run_tests()` is declared in the header, but its test implementation is not included in the code shown in this documentation. ( remove it used while tesing the library )
    

## 13. Files

- `modbus_rtu.h`: Public API declarations, function-code definitions, and protocol limits.
    
- `modbus_rtu.c`: Request builders, CRC functions, request validation, expected response-length calculation, and response parsing.


Improvements and testing need to do : 

| Priority | Improvement                                                                | Why it matters                                                                                                            |
| -------- | -------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------- |
| P0       | Fix inconsistent error codes in `modbus_expected_response_length()`        | Unsupported functions currently may return the wrong error code.                                                          |
| P0       | Define `MODBUS_MAX_RTU_ADU_LENGTH` as `256U`                               | Removes magic numbers and makes buffer limits consistent.                                                                 |
| P0       | Add comprehensive unit tests                                               | Catches CRC errors, invalid addresses, boundary conditions, malformed frames, and buffer overflows.                       |
| P0       | Validate response slave ID, function code, byte count, and length strictly | Prevents accepting invalid or unexpected responses.                                                                       |
| P0       | Implement UART transaction handling in a separate module                   | The current library builds and parses frames; a complete master also needs transmission, reception, and timeout handling. |
| P1       | Implement RTU frame timing using the 1.5- and 3.5-character intervals      | Helps detect incomplete frames and separate consecutive messages correctly.                                               |
| P1       | Standardize error codes and API documentation                              | Makes debugging and integration with the L511 SDK easier.                                                                 |
| P1       | Test with compiler warnings, sanitizers, and fuzzing                       | Helps uncover memory errors, undefined behavior, and unexpected parser failures.                                          |
| P1       | Test on real hardware with the L511 master and ESP32 slave                 |                                                                                                                           |