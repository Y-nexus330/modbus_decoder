/*
 * modbus_rtu.h
 * -----------------------------------------------------------------------------
 *  Compact Modbus RTU frame decoder for PIC (XC8 / MPLAB X).
 *
 *  What this module IS:
 *    - A zero-copy decoder that turns a CRC-validated RTU frame into a
 *      structured PDU descriptor your application can read directly.
 *    - Built-in coverage for FC03, FC04, FC06, FC10 (=16 decimal).
 *    - Extension hook (mb_register_fc) so adding FC01/02/05/15/17 etc. is a
 *      few lines, no surgery in the core.
 *    - Two callbacks (event / error) so you can hand work to your app layer
 *      and react to malformed traffic in one place.
 *
 *  What this module IS NOT:
 *    - It does NOT own the UART. The transport (EUSART RX ISR + 3.5-char
 *      silence timer + CRC check) lives in your existing project. See the
 *      annotated example in pic_uart_glue.c for a recommended wiring.
 *    - It does NOT allocate. All payload pointers in mb_pdu_t alias into the
 *      caller's frame buffer; that buffer must stay live until the event
 *      callback returns.
 *
 *  Build switches:
 *    MB_VERIFY_CRC       (default 1)   set to 0 if your transport already
 *                                      stripped/validated the CRC bytes
 *    MB_MAX_FC_HANDLERS  (default 8)   max number of user-registered FCs
 *    MB_USE_CRC_TABLE    (default 0)   1 => 512-byte flash table, faster CRC
 *
 *  Frame layout assumed by mb_feed_frame():
 *
 *      +---------+---------+----------- ... ---------+---------+---------+
 *      | Address |   FC    |         PDU body         | CRC lo  | CRC hi  |
 *      +---------+---------+----------- ... ---------+---------+---------+
 *         1 byte    1 byte         N bytes (0..252)     1 byte    1 byte
 *
 *      Min total = 4 bytes  (theoretical), 5 bytes for an exception PDU.
 *      Max total = 256 bytes per Modbus spec.
 *
 *  Byte-to-register mapping is documented per FC inside modbus_rtu.c and in
 *  README.md (section "Byte-to-register mapping reference").
 * -----------------------------------------------------------------------------
 */
#ifndef MODBUS_RTU_H
#define MODBUS_RTU_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* -------------------- build-time configuration -------------------------- */
#ifndef MB_VERIFY_CRC
#define MB_VERIFY_CRC       1
#endif
#ifndef MB_MAX_FC_HANDLERS
#define MB_MAX_FC_HANDLERS  8
#endif
#ifndef MB_USE_CRC_TABLE
#define MB_USE_CRC_TABLE    0
#endif

/* -------------------- Modbus exception codes (spec sec. 7) -------------- */
typedef enum {
    MB_EX_NONE                   = 0x00,
    MB_EX_ILLEGAL_FUNCTION       = 0x01,
    MB_EX_ILLEGAL_DATA_ADDRESS   = 0x02,
    MB_EX_ILLEGAL_DATA_VALUE     = 0x03,
    MB_EX_SERVER_DEVICE_FAILURE  = 0x04,
    MB_EX_ACKNOWLEDGE            = 0x05,
    MB_EX_SERVER_DEVICE_BUSY     = 0x06,
    MB_EX_NEGATIVE_ACK           = 0x07,
    MB_EX_MEMORY_PARITY_ERROR    = 0x08,
    MB_EX_GATEWAY_PATH_UNAVAIL   = 0x0A,
    MB_EX_GATEWAY_TARGET_FAIL    = 0x0B
} mb_exception_t;

/* -------------------- decoder status / error categories ----------------- */
typedef enum {
    MB_OK = 0,
    MB_ERR_TOO_SHORT,          /* frame shorter than minimum */
    MB_ERR_TOO_LONG,           /* frame exceeds Modbus 256-byte limit */
    MB_ERR_BAD_CRC,            /* CRC mismatch */
    MB_ERR_FRAMING,            /* caller signalled UART break / parity / overrun */
    MB_ERR_BAD_BYTECOUNT,      /* BC field inconsistent with frame length */
    MB_ERR_BAD_QUANTITY,       /* register count outside legal range */
    MB_ERR_ADDRESS_FILTERED,   /* slave mode: frame not for our address */
    MB_ERR_UNKNOWN_FC          /* no built-in or registered handler for this FC */
} mb_status_t;

/* -------------------- bus role ------------------------------------------ */
typedef enum {
    MB_ROLE_SLAVE   = 0,       /* decode incoming bytes as a request   */
    MB_ROLE_MASTER  = 1,       /* decode incoming bytes as a response  */
    MB_ROLE_SNIFFER = 2        /* try response first, then request     */
} mb_role_t;

/* -------------------- decoded PDU descriptor ---------------------------- */
typedef struct {
    uint8_t        slave;          /* address byte (frame[0]) */
    uint8_t        fc;             /* function code with bit 7 cleared */
    bool           is_exception;   /* true => peer returned an exception PDU */
    bool           is_response;    /* set per role hint or sniffer result */
    mb_exception_t exception_code; /* valid only when is_exception=true */

    /* FC-specific payload view. Pointers alias into the caller's frame buffer. */
    union {
        /* FC03 / FC04 request */
        struct {
            uint16_t start_addr;
            uint16_t quantity;
        } read_req;

        /* FC03 / FC04 response */
        struct {
            uint8_t        byte_count;
            uint16_t       quantity;   /* = byte_count / 2 */
            const uint8_t *data;       /* big-endian register pairs */
        } read_resp;

        /* FC06 request and response (identical wire format) */
        struct {
            uint16_t reg_addr;
            uint16_t value;
        } write_single;

        /* FC16 (0x10) request */
        struct {
            uint16_t       start_addr;
            uint16_t       quantity;
            uint8_t        byte_count;
            const uint8_t *data;       /* big-endian register pairs */
        } write_multi_req;

        /* FC16 (0x10) response (echo of addr + qty) */
        struct {
            uint16_t start_addr;
            uint16_t quantity;
        } write_multi_resp;

        /* Generic view, used for user-registered FCs that don't populate
         * a typed field, or for unknown FCs surfaced via error callback. */
        struct {
            const uint8_t *raw;
            uint16_t       raw_len;
        } raw;
    } u;
} mb_pdu_t;

/* -------------------- application callbacks ----------------------------- */
typedef void (*mb_event_cb_t)(const mb_pdu_t *pdu, void *ctx);
typedef void (*mb_error_cb_t)(mb_status_t   status,
                              const uint8_t *frame,
                              uint16_t       len,
                              void          *ctx);

/* -------------------- extensibility: register a custom FC --------------- */
typedef mb_status_t (*mb_fc_decoder_t)(const uint8_t *pdu_body,
                                       uint16_t       pdu_len,
                                       mb_pdu_t      *out);

typedef struct {
    uint8_t          fc;
    mb_fc_decoder_t  decode_request;   /* may be NULL */
    mb_fc_decoder_t  decode_response;  /* may be NULL */
} mb_fc_handler_t;

/* -------------------- public API ---------------------------------------- */

/* my_address: 0 means "no filter" (useful for MB_ROLE_MASTER or sniffer). */
void        mb_init           (uint8_t my_address);
void        mb_set_event_cb   (mb_event_cb_t cb, void *ctx);
void        mb_set_error_cb   (mb_error_cb_t cb, void *ctx);
mb_status_t mb_register_fc    (const mb_fc_handler_t *handler);

/* Feed one complete RTU frame (addr ... CRC inclusive).
 *   - On success the event callback fires with the decoded PDU
 *     and the function returns MB_OK.
 *   - On any failure the error callback fires and the error code
 *     is also returned for inline handling.
 * The frame buffer must remain valid for the duration of the callback.
 */
mb_status_t mb_feed_frame     (const uint8_t *frame, uint16_t len, mb_role_t role);

/* Convenience: pull register N (0-based) out of a FC03/04 response or
 * FC16 request payload. Returns 0 if idx is out of range. */
uint16_t    mb_get_register   (const mb_pdu_t *pdu, uint16_t idx);

/* CRC-16 (poly 0xA001, init 0xFFFF). Exposed so your transport can share it. */
uint16_t    mb_crc16          (const uint8_t *buf, uint16_t len);

/* Optional: human-readable strings, useful for diagnostics. */
const char *mb_status_str     (mb_status_t s);
const char *mb_exception_str  (mb_exception_t e);
const char *mb_fc_name        (uint8_t fc);

#ifdef __cplusplus
}
#endif
#endif /* MODBUS_RTU_H */
