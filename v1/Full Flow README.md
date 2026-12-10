# L511 Modbus RTU over MQTT

Read and write Modbus RTU devices remotely through a cellular **L511 module**.

- **PC script** (Python) builds a Modbus request and publishes it over MQTT.
- **L511 firmware** (C) forwards it to the Modbus slave on its UART and publishes the reply back.

```
PC (Python) ──MQTT──► Broker ──MQTT──► L511 (C) ──UART 9600 8N1──► Modbus slave
     ▲                                    │
     └────────── MQTT response ◄──────────┘
```

---

## 1. Message Format

Every MQTT payload, in both directions, is:

| Bytes | Content |
|---|---|
| `0..3` | **Packet ID**: uint32, big-endian, never 0 |
| `4..`  | **Raw Modbus RTU frame** including CRC (low byte first) |

The reply echoes the same packet ID, so the PC can match it to its request.

Example (slave 1, read 2 holding registers from address 0, packet ID 7):
`00 00 00 07 | 01 03 00 00 00 02 C4 0B`

| Direction | Topic | QoS |
|---|---|---|
| PC → L511 | `l511/device01/cmd` | 1 |
| L511 → PC | `l511/device1/data` | 1 |

> `device01` (command) and `device1` (data) differ on purpose in both programs. Change both sides together.

---

## 2. Complete Flow

```mermaid
flowchart TD
    subgraph PC1["💻 PC: send"]
        A1["Menu: 1 - Build and send"] --> A2["read_packet_id<br/>reject an ID that is already pending"]
        A2 --> A3["build_request<br/>slave, function, address, quantity or value<br/>append_crc"]
        A3 --> A4["Frame check: CRC valid, length at most 256"]
        A4 --> A5["Confirm y/n"]
        A5 -->|y| A6["submit<br/>1. reserve ID in pending<br/>2. payload = ID 4B + frame<br/>3. publish QoS1 to cmd topic<br/>4. wait for PUBACK, 5 s"]
    end

    A6 --> BR1[("☁️ MQTT broker")]
    BR1 --> B1

    subgraph FW1["📟 L511: receive (SDK MQTT context)"]
        B1["mqtt_message_callback<br/>topic = cmd? payload not empty?"] --> B2["modbus_queue_push_payload<br/>length 8 to 260, ID not 0, queue not full"]
        B2 --> B3[["Queue, 8 slots<br/>slot[head % 8], head++"]]
    end

    subgraph FW2["📟 L511: worker (app_open_task, polls every tick)"]
        B3 --> C1["modbus_queue_pop<br/>slot[tail % 8], tail++"]
        C1 --> C2["modbus_validate_crc"]
        C2 --> C3["modbus_expected_response_length"]
        C3 --> C4["modbus_run_transaction<br/>drain UART RX, write frame<br/>poll RX up to 400 times"]
        C4 --> C5["modbus_parse_response"]
        C5 --> C6["mqtt_publish_modbus_response<br/>payload = ID 4B + raw response<br/>publish QoS1 to data topic"]
    end

    C4 <-- "UART" --> SL["🏭 Modbus RTU slave"]
    C6 --> BR2[("☁️ MQTT broker")]
    BR2 --> D1

    subgraph PC2["💻 PC: receive (MQTT thread)"]
        D1["on_message<br/>payload at least 4 B, split ID and frame"] --> D2["Pop ID from pending<br/>unknown or late: ignore"]
        D2 --> D3["validate_response<br/>CRC, slave, function, byte count, write echo"]
        D3 --> D4["Print values or Modbus exception<br/>packet ID is free again"]
    end
```

**Drop points.** Any failed check in the L511 (callback, CRC, length, timeout, parse) only logs on the debug UART and sends **no reply**.

A slave exception reply (function code with bit `0x80` set) is cut to 5 bytes and **is forwarded** to the PC.

---

## 3. L511 Boot Sequence

```mermaid
flowchart LR
    A["user_app_init"] --> B["init_cdc_uart<br/>debug log"] --> C["gpio_config<br/>pins 18 TX, 17 RX"] --> D["uart_config<br/>STUART 9600 8N1"] --> E["Create task<br/>'mqtt_modbus'"] --> F["app_network_init<br/>register, data call<br/>retry every 5 s"] --> G["app_mqtt_init<br/>connect, subscribe cmd"] --> H(["Worker loop"])
```

---

## 4. Functions

### PC script

| Function | Does |
|---|---|
| `read_packet_id` | Asks for an ID that is not pending |
| `build_request` | Prompts for the parameters, returns `(frame, slave, function)` |
| `modbus_crc16`, `append_crc`, `check_crc` | CRC-16/Modbus |
| `submit` | Reserves the ID before publishing, publishes, rolls back on failure |
| `on_message` | Splits ID and frame, looks up the request, validates, prints |
| `validate_response` | Checks the reply against the request and decodes exceptions |

Supported function codes: **01, 02, 03, 04, 05, 06, 15, 16**.

### L511 firmware

| Function                                                                          | Does                                                                      |
| --------------------------------------------------------------------------------- | ------------------------------------------------------------------------- |
| `user_app_init`                                                                   | Entry point: init, GPIO, UART, start the worker task                      |
| `app_network_init`                                                                | Network registration and data call (APN `IOT.COM`), retries until success |
| `app_mqtt_init`                                                                   | Connects to the broker and subscribes to the cmd topic                    |
| `mqtt_message_callback`                                                           | Producer: filters and enqueues incoming requests                          |
| `modbus_queue_push_payload` / `modbus_queue_pop`                                  | Lock-free ring buffer, one producer and one consumer                      |
| `app_open_task`                                                                   | Consumer: worker loop                                                     |
| `modbus_process_queued_request`                                                   | Runs one full request (steps C2 to C6 above)                              |
| `modbus_run_transaction`                                                          | UART write, then read until the expected length or timeout                |
| `mqtt_publish_modbus_response`                                                    | Prepends the ID and publishes                                             |
| `modbus_validate_crc`, `modbus_expected_response_length`, `modbus_parse_response` | Provided by `modbus_rtu.h`                                                |

---

## 5. Configuration

| Setting | PC script (env var) | L511 firmware (`#define`) |
|---|---|---|
| Broker | `MQTT_HOST` / `MQTT_PORT`: `broker.emqx.io` / `1883` | `broker.emqx.io` / `1883` |
| Credentials | `MQTT_USERNAME` / `MQTT_PASSWORD`: `1234` / `abcd` | `1234` / `abcd` |
| Command topic | `MQTT_COMMAND_TOPIC` | `MQTT_CMD_TOPIC` |
| Response topic | `MQTT_RESPONSE_TOPIC` | `MQTT_TOPIC` |
| Client ID | `modbus-pc-<random>` | `l511_device1` |
| UART | n/a | STUART, 9600, 8-N-1, TX pin 18, RX pin 17 |
| Cellular | n/a | APN `IOT.COM`, CID 2, IPv4v6 |
| Limits | max frame 256 B | queue 8, frame 256 B, timeout 400 polls |

Run the PC script: `pip install "paho-mqtt>=2.0"` then `python modbus_mqtt_client.py`

---


