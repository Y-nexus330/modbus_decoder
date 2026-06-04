# Compact Modbus RTU decoder for PIC (XC8 / MPLAB X)

Drop-in decoder that turns CRC-validated Modbus RTU frames into a structured
PDU your firmware can read directly. Built-in support for FC03, FC04, FC06,
FC16; clean extension path for the rest of the FC table; one event callback
and one error callback to your application.

## Files

| File | Role |
|---|---|
| `modbus_rtu.h` | Public API: enums, `mb_pdu_t`, callbacks, extension hook |
| `modbus_rtu.c` | Frame dispatcher + built-in FC03/04/06/16 decoders |
| `modbus_rtu_crc.c` | Modbus CRC-16 (bitwise default, optional 512 B table) |
| `pic_uart_glue.c` | Annotated example: EUSART RX ISR + 3.5-char timer + `mb_feed_frame()` |
| `test_harness/test_decode.c` | Host-side C99 test harness |
| `test_harness/captured_frames.h` | Real frames from your production capture + synthetic edge cases |

## Integration in 5 lines

```c
#include "modbus_rtu.h"

mb_init(MY_SLAVE_ADDR);                // 0 disables address filtering
mb_set_event_cb(on_event, NULL);
mb_set_error_cb(on_error, NULL);
mb_feed_frame(buf, len, MB_ROLE_SLAVE); // call from main loop, never ISR
```

That's it for the decoder. Your existing EUSART/CRC transport keeps doing what
it already does; this module just consumes complete frames.

## Build switches

| Macro | Default | Effect |
|---|---|---|
| `MB_VERIFY_CRC` | `1` | Re-checks CRC inside `mb_feed_frame`. Set to `0` if the transport already stripped or validated the CRC bytes (saves ~150 cyc/byte). |
| `MB_USE_CRC_TABLE` | `0` | `1` = 512-byte flash table, ~5× faster CRC. Worth flipping above 38 400 baud on PIC16. |
| `MB_MAX_FC_HANDLERS` | `8` | Slots for user-registered FC decoders. |

## Running the test harness

The harness compiles standalone on the host so you don't need a PIC board for
acceptance verification. It returns exit code 0 iff every vector matches its
expected status.

```bash
cd test_harness
gcc -std=c99 -Wall -Wextra -I.. test_decode.c \
    ../modbus_rtu.c ../modbus_rtu_crc.c -o test_decode
./test_decode
```

The harness exercises:

* **6 real frames** lifted verbatim from your production capture
  (`Error 210 Brake drive Error rst display.txt`, `2118 PLC Communication
  Eror.txt`) — FC03 requests/responses + an FC16 17-register write to
  `0x13EB` and its echo response. CRCs are real and match the live system.
* **8 synthetic frames** that exercise every error path: exception PDUs
  (FC03 / FC16), bad CRC, too-short frame, illegal quantity (`qty=0`),
  inconsistent `byte_count`, FC06 write-single, and an unknown function code.

## Adding a new function code

```c
static mb_status_t my_fc05_req(const uint8_t *p, uint16_t n, mb_pdu_t *o) {
    if (n != 4) return MB_ERR_TOO_SHORT;
    /* fill o->u.raw or extend the union for typed access */
    o->u.raw.raw = p; o->u.raw.raw_len = n;
    return MB_OK;
}
static const mb_fc_handler_t fc05_h = { 0x05, my_fc05_req, my_fc05_req };
mb_register_fc(&fc05_h);
```

No surgery in the core. The dispatcher consults the user table after the
built-ins, before falling through to `MB_ERR_UNKNOWN_FC`.

---

# Byte-to-register mapping reference

All multi-byte fields on the wire are **big-endian** (most-significant byte
first). The decoder swaps them into native `uint16_t` values for you.

The textbook frame layout is always:

```
+---------+---------+----------- ... ---------+---------+---------+
| Address |   FC    |         PDU body         | CRC lo  | CRC hi  |
+---------+---------+----------- ... ---------+---------+---------+
   1 byte    1 byte         N bytes (0..252)    1 byte    1 byte
```

Minimum total = 4 bytes; 5 bytes for an exception PDU. Maximum 256 bytes.

## FC 03 / FC 04 — Read Holding Registers / Read Input Registers

**Request** (8 bytes):

| Offset | Field | Decoded into |
|---|---|---|
| 0 | Slave address | `pdu.slave` |
| 1 | Function code (`0x03` / `0x04`) | `pdu.fc` |
| 2–3 | Start address (BE) | `pdu.u.read_req.start_addr` |
| 4–5 | Quantity (BE), 1…125 | `pdu.u.read_req.quantity` |
| 6–7 | CRC (lo, hi) | checked, not exposed |

**Response** (5 + 2N bytes):

| Offset | Field | Decoded into |
|---|---|---|
| 0 | Slave address | `pdu.slave` |
| 1 | FC | `pdu.fc` |
| 2 | Byte count (= 2N) | `pdu.u.read_resp.byte_count` |
| 3 … 3+2N−1 | Register data (BE pairs) | `pdu.u.read_resp.data` |
| 3+2N … +1 | CRC | checked |

Use `mb_get_register(pdu, idx)` to extract register `idx` (0-based) as a
host-endian `uint16_t`.

## FC 06 — Write Single Register

Request and response are byte-for-byte identical (echo).

| Offset | Field | Decoded into |
|---|---|---|
| 0 | Address | `pdu.slave` |
| 1 | `0x06` | `pdu.fc` |
| 2–3 | Register address (BE) | `pdu.u.write_single.reg_addr` |
| 4–5 | Register value (BE) | `pdu.u.write_single.value` |
| 6–7 | CRC | checked |

## FC 16 (0x10) — Write Multiple Registers

**Request** (9 + 2N bytes):

| Offset | Field | Decoded into |
|---|---|---|
| 0 | Address | `pdu.slave` |
| 1 | `0x10` | `pdu.fc` |
| 2–3 | Start address (BE) | `pdu.u.write_multi_req.start_addr` |
| 4–5 | Quantity (BE), 1…123 | `pdu.u.write_multi_req.quantity` |
| 6 | Byte count (= 2 × quantity) | `pdu.u.write_multi_req.byte_count` |
| 7 … 7+2N−1 | Register data (BE pairs) | `pdu.u.write_multi_req.data` |
| 7+2N … +1 | CRC | checked |

**Response** (8 bytes — echo of address + quantity):

| Offset | Field | Decoded into |
|---|---|---|
| 0 | Address | `pdu.slave` |
| 1 | `0x10` | `pdu.fc` |
| 2–3 | Start address (BE) | `pdu.u.write_multi_resp.start_addr` |
| 4–5 | Quantity (BE) | `pdu.u.write_multi_resp.quantity` |
| 6–7 | CRC | checked |

## Exception PDU (any FC, 5 bytes)

| Offset | Field | Decoded into |
|---|---|---|
| 0 | Address | `pdu.slave` |
| 1 | `FC | 0x80` | `pdu.fc` carries FC with bit 7 cleared, `pdu.is_exception = true` |
| 2 | Exception code | `pdu.exception_code` (use `mb_exception_str()`) |
| 3–4 | CRC | checked |

Standard exception codes the decoder labels for you:

| Code | Symbol | Meaning |
|---|---|---|
| 0x01 | `MB_EX_ILLEGAL_FUNCTION` | FC not implemented by the server |
| 0x02 | `MB_EX_ILLEGAL_DATA_ADDRESS` | Register address (or range) not allowed |
| 0x03 | `MB_EX_ILLEGAL_DATA_VALUE` | Value or quantity is out of range |
| 0x04 | `MB_EX_SERVER_DEVICE_FAILURE` | Unrecoverable error in the server |
| 0x05 | `MB_EX_ACKNOWLEDGE` | Long operation accepted, poll for result |
| 0x06 | `MB_EX_SERVER_DEVICE_BUSY` | Retry later |
| 0x07 | `MB_EX_NEGATIVE_ACK` | Server cannot perform programming functions |
| 0x08 | `MB_EX_MEMORY_PARITY_ERROR` | Extended memory check failed |
| 0x0A | `MB_EX_GATEWAY_PATH_UNAVAIL` | Gateway misconfigured |
| 0x0B | `MB_EX_GATEWAY_TARGET_FAIL` | Gateway timed out talking to target |

## Decoder error categories (transport / framing problems)

Surfaced through `on_error(mb_status_t, ...)`:

| Status | When |
|---|---|
| `MB_ERR_TOO_SHORT` | < 4 bytes, or PDU body smaller than the FC requires |
| `MB_ERR_TOO_LONG` | > 256 bytes |
| `MB_ERR_BAD_CRC` | CRC field doesn't match recomputed value |
| `MB_ERR_FRAMING` | Caller signalled UART break / parity / overrun |
| `MB_ERR_BAD_BYTECOUNT` | `BC` field inconsistent with frame length |
| `MB_ERR_BAD_QUANTITY` | Quantity outside 1…125 (reads) or 1…123 (writes) |
| `MB_ERR_ADDRESS_FILTERED` | Slave mode: frame addressed to someone else |
| `MB_ERR_UNKNOWN_FC` | No built-in or registered decoder for this FC |

These are the protocol- and framing-level "errors" you want the application
to count and react to — typically by bumping a diagnostic counter and, for
slave mode, returning the appropriate Modbus exception PDU.
