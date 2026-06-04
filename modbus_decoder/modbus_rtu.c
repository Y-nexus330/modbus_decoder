/*
 * modbus_rtu.c
 * -----------------------------------------------------------------------------
 *  Frame dispatcher + built-in decoders for FC03, FC04, FC06, FC10 (=16).
 *
 *  Byte-to-register mapping reference (all multi-byte fields are big-endian
 *  on the wire — most-significant byte first):
 *
 *  FC03 / FC04 - Read Holding / Input Registers
 *  --------------------------------------------
 *    Request (8 bytes on the wire):
 *      [0] address
 *      [1] function code (0x03 or 0x04)
 *      [2] start address high
 *      [3] start address low
 *      [4] quantity high          1..125 legal
 *      [5] quantity low
 *      [6] CRC low
 *      [7] CRC high
 *
 *    Response (5 + 2N bytes):
 *      [0] address
 *      [1] function code
 *      [2] byte count             = 2 * N
 *      [3..3+2N-1] register data  reg0_hi reg0_lo reg1_hi reg1_lo ...
 *      [3+2N]   CRC low
 *      [3+2N+1] CRC high
 *
 *  FC06 - Write Single Register (request and response are byte-identical)
 *  ----------------------------------------------------------------------
 *      [0] address
 *      [1] 0x06
 *      [2] register address high
 *      [3] register address low
 *      [4] register value high
 *      [5] register value low
 *      [6] CRC low
 *      [7] CRC high
 *
 *  FC16 (0x10) - Write Multiple Registers
 *  --------------------------------------
 *    Request (9 + 2N bytes):
 *      [0] address
 *      [1] 0x10
 *      [2] start address high
 *      [3] start address low
 *      [4] quantity high          1..123 legal
 *      [5] quantity low
 *      [6] byte count             = 2 * N
 *      [7..7+2N-1] register data
 *      [7+2N]   CRC low
 *      [7+2N+1] CRC high
 *
 *    Response (8 bytes):
 *      [0] address
 *      [1] 0x10
 *      [2..5] echo of start address + quantity
 *      [6] CRC low
 *      [7] CRC high
 *
 *  Exception PDU (5 bytes, returned by slave for any FC on error)
 *  --------------------------------------------------------------
 *      [0] address
 *      [1] FC | 0x80
 *      [2] exception code (see mb_exception_t)
 *      [3] CRC low
 *      [4] CRC high
 * -----------------------------------------------------------------------------
 */

#include "modbus_rtu.h"

#define MB_FRAME_MIN          4u
#define MB_FRAME_MAX          256u
#define MB_FC_EXCEPTION_MASK  0x80u

#define RD16_BE(p)  ((uint16_t)(((uint16_t)((const uint8_t*)(p))[0] << 8) | \
                                 ((const uint8_t*)(p))[1]))

/* ===================== module-static state ============================== */
static uint8_t        s_my_address = 0;
static mb_event_cb_t  s_event_cb   = (mb_event_cb_t)0;
static void          *s_event_ctx  = (void*)0;
static mb_error_cb_t  s_error_cb   = (mb_error_cb_t)0;
static void          *s_error_ctx  = (void*)0;

static mb_fc_handler_t s_fc_tab[MB_MAX_FC_HANDLERS];
static uint8_t         s_fc_tab_n = 0;

/* ===================== helpers ========================================== */
static void fire_error(mb_status_t st, const uint8_t *f, uint16_t n) {
    if (s_error_cb) s_error_cb(st, f, n, s_error_ctx);
}
static void fire_event(const mb_pdu_t *p) {
    if (s_event_cb) s_event_cb(p, s_event_ctx);
}
static const mb_fc_handler_t *find_handler(uint8_t fc) {
    uint8_t i;
    for (i = 0; i < s_fc_tab_n; ++i)
        if (s_fc_tab[i].fc == fc) return &s_fc_tab[i];
    return (const mb_fc_handler_t*)0;
}

/* ===================== built-in FC decoders ============================= */

/* FC03 / FC04 request: 4 PDU bytes after addr+fc */
static mb_status_t dec_read_req(const uint8_t *p, uint16_t n, mb_pdu_t *o) {
    if (n != 4) return MB_ERR_TOO_SHORT;
    o->u.read_req.start_addr = RD16_BE(p);
    o->u.read_req.quantity   = RD16_BE(p + 2);
    if (o->u.read_req.quantity < 1 || o->u.read_req.quantity > 125)
        return MB_ERR_BAD_QUANTITY;
    return MB_OK;
}

/* FC03 / FC04 response: byte_count + data */
static mb_status_t dec_read_resp(const uint8_t *p, uint16_t n, mb_pdu_t *o) {
    uint8_t bc;
    if (n < 1) return MB_ERR_TOO_SHORT;
    bc = p[0];
    if ((uint16_t)bc + 1u != n) return MB_ERR_BAD_BYTECOUNT;
    if (bc == 0 || (bc & 1u))    return MB_ERR_BAD_BYTECOUNT;
    o->u.read_resp.byte_count = bc;
    o->u.read_resp.quantity   = (uint16_t)(bc >> 1);
    o->u.read_resp.data       = p + 1;
    return MB_OK;
}

/* FC06: same wire format for request and response */
static mb_status_t dec_write_single(const uint8_t *p, uint16_t n, mb_pdu_t *o) {
    if (n != 4) return MB_ERR_TOO_SHORT;
    o->u.write_single.reg_addr = RD16_BE(p);
    o->u.write_single.value    = RD16_BE(p + 2);
    return MB_OK;
}

/* FC16 request: 5 fixed bytes + 2N data bytes */
static mb_status_t dec_write_multi_req(const uint8_t *p, uint16_t n, mb_pdu_t *o) {
    uint16_t qty;
    uint8_t  bc;
    if (n < 5) return MB_ERR_TOO_SHORT;
    qty = RD16_BE(p + 2);
    bc  = p[4];
    if (qty < 1 || qty > 123)        return MB_ERR_BAD_QUANTITY;
    if (bc != (uint8_t)(qty * 2u))   return MB_ERR_BAD_BYTECOUNT;
    if ((uint16_t)bc + 5u != n)      return MB_ERR_BAD_BYTECOUNT;
    o->u.write_multi_req.start_addr = RD16_BE(p);
    o->u.write_multi_req.quantity   = qty;
    o->u.write_multi_req.byte_count = bc;
    o->u.write_multi_req.data       = p + 5;
    return MB_OK;
}

/* FC16 response: echo of start addr + qty */
static mb_status_t dec_write_multi_resp(const uint8_t *p, uint16_t n, mb_pdu_t *o) {
    if (n != 4) return MB_ERR_TOO_SHORT;
    o->u.write_multi_resp.start_addr = RD16_BE(p);
    o->u.write_multi_resp.quantity   = RD16_BE(p + 2);
    if (o->u.write_multi_resp.quantity < 1 ||
        o->u.write_multi_resp.quantity > 123)
        return MB_ERR_BAD_QUANTITY;
    return MB_OK;
}

/* Dispatch by FC. Falls through to user-registered handlers, then raw view. */
static mb_status_t dispatch(uint8_t fc, bool resp,
                            const uint8_t *body, uint16_t blen,
                            mb_pdu_t *o)
{
    const mb_fc_handler_t *h;
    mb_fc_decoder_t fn;

    switch (fc) {
        case 0x03:
        case 0x04:
            return resp ? dec_read_resp(body, blen, o)
                        : dec_read_req (body, blen, o);
        case 0x06:
            return dec_write_single(body, blen, o);
        case 0x10:
            return resp ? dec_write_multi_resp(body, blen, o)
                        : dec_write_multi_req (body, blen, o);
        default:
            break;
    }

    h = find_handler(fc);
    if (h) {
        fn = resp ? h->decode_response : h->decode_request;
        if (fn) return fn(body, blen, o);
    }

    o->u.raw.raw     = body;
    o->u.raw.raw_len = blen;
    return MB_ERR_UNKNOWN_FC;
}

/* ===================== public API ======================================= */

void mb_init(uint8_t my_address) {
    s_my_address = my_address;
    s_event_cb = (mb_event_cb_t)0; s_event_ctx = (void*)0;
    s_error_cb = (mb_error_cb_t)0; s_error_ctx = (void*)0;
    s_fc_tab_n = 0;
}
void mb_set_event_cb(mb_event_cb_t cb, void *ctx) { s_event_cb = cb; s_event_ctx = ctx; }
void mb_set_error_cb(mb_error_cb_t cb, void *ctx) { s_error_cb = cb; s_error_ctx = ctx; }

mb_status_t mb_register_fc(const mb_fc_handler_t *h) {
    if (!h) return MB_ERR_UNKNOWN_FC;
    if (s_fc_tab_n >= MB_MAX_FC_HANDLERS) return MB_ERR_TOO_LONG;
    s_fc_tab[s_fc_tab_n++] = *h;
    return MB_OK;
}

uint16_t mb_get_register(const mb_pdu_t *p, uint16_t idx) {
    const uint8_t *d = (const uint8_t*)0;
    uint16_t q = 0;
    if (!p || p->is_exception) return 0;
    if (p->fc == 0x03 || p->fc == 0x04) {
        d = p->u.read_resp.data; q = p->u.read_resp.quantity;
    } else if (p->fc == 0x10 && !p->is_response) {
        d = p->u.write_multi_req.data; q = p->u.write_multi_req.quantity;
    } else {
        return 0;
    }
    if (idx >= q) return 0;
    return RD16_BE(d + (idx * 2u));
}

mb_status_t mb_feed_frame(const uint8_t *frame, uint16_t len, mb_role_t role) {
    mb_pdu_t pdu;
    uint8_t  raw_fc;
    bool     ex;
    const uint8_t *body;
    uint16_t       blen;
    mb_status_t    st;

    pdu.exception_code = MB_EX_NONE;
    pdu.is_exception   = false;
    pdu.is_response    = (role == MB_ROLE_MASTER);

    if (!frame)                 { fire_error(MB_ERR_FRAMING,   frame, len); return MB_ERR_FRAMING;   }
    if (len < MB_FRAME_MIN)     { fire_error(MB_ERR_TOO_SHORT, frame, len); return MB_ERR_TOO_SHORT; }
    if (len > MB_FRAME_MAX)     { fire_error(MB_ERR_TOO_LONG,  frame, len); return MB_ERR_TOO_LONG;  }

#if MB_VERIFY_CRC
    {
        uint16_t calc = mb_crc16(frame, (uint16_t)(len - 2u));
        uint16_t rx   = (uint16_t)frame[len - 2u] |
                        ((uint16_t)frame[len - 1u] << 8);
        if (calc != rx) { fire_error(MB_ERR_BAD_CRC, frame, len); return MB_ERR_BAD_CRC; }
    }
#endif

    pdu.slave = frame[0];
    if (s_my_address != 0 && role == MB_ROLE_SLAVE &&
        pdu.slave != s_my_address && pdu.slave != 0x00 /* broadcast */) {
        fire_error(MB_ERR_ADDRESS_FILTERED, frame, len);
        return MB_ERR_ADDRESS_FILTERED;
    }

    raw_fc           = frame[1];
    ex               = (raw_fc & MB_FC_EXCEPTION_MASK) != 0u;
    pdu.fc           = (uint8_t)(raw_fc & 0x7Fu);
    pdu.is_exception = ex;

    body = &frame[2];
    blen = (uint16_t)(len - 4u);   /* strip addr + fc + 2 CRC bytes */

    if (ex) {
        if (blen != 1u) { fire_error(MB_ERR_TOO_SHORT, frame, len); return MB_ERR_TOO_SHORT; }
        pdu.exception_code = (mb_exception_t)body[0];
        pdu.is_response    = true;
        fire_event(&pdu);
        return MB_OK;
    }

    if (role == MB_ROLE_SNIFFER) {
        st = dispatch(pdu.fc, true, body, blen, &pdu);
        if (st == MB_OK) { pdu.is_response = true;  fire_event(&pdu); return MB_OK; }
        st = dispatch(pdu.fc, false, body, blen, &pdu);
        if (st == MB_OK) { pdu.is_response = false; fire_event(&pdu); return MB_OK; }
    } else {
        st = dispatch(pdu.fc, pdu.is_response, body, blen, &pdu);
        if (st == MB_OK) { fire_event(&pdu); return MB_OK; }
    }

    fire_error(st, frame, len);
    return st;
}

/* ===================== diagnostics strings ============================== */
const char *mb_status_str(mb_status_t s) {
    switch (s) {
        case MB_OK:                    return "OK";
        case MB_ERR_TOO_SHORT:         return "frame too short";
        case MB_ERR_TOO_LONG:          return "frame too long";
        case MB_ERR_BAD_CRC:           return "CRC mismatch";
        case MB_ERR_FRAMING:           return "UART framing/parity/overrun";
        case MB_ERR_BAD_BYTECOUNT:     return "inconsistent byte count";
        case MB_ERR_BAD_QUANTITY:      return "register quantity out of range";
        case MB_ERR_ADDRESS_FILTERED:  return "address not for us";
        case MB_ERR_UNKNOWN_FC:        return "unknown function code";
        default:                       return "unknown status";
    }
}
const char *mb_exception_str(mb_exception_t e) {
    switch (e) {
        case MB_EX_NONE:                  return "none";
        case MB_EX_ILLEGAL_FUNCTION:      return "illegal function";
        case MB_EX_ILLEGAL_DATA_ADDRESS:  return "illegal data address";
        case MB_EX_ILLEGAL_DATA_VALUE:    return "illegal data value";
        case MB_EX_SERVER_DEVICE_FAILURE: return "server device failure";
        case MB_EX_ACKNOWLEDGE:           return "acknowledge";
        case MB_EX_SERVER_DEVICE_BUSY:    return "server device busy";
        case MB_EX_NEGATIVE_ACK:          return "negative acknowledge";
        case MB_EX_MEMORY_PARITY_ERROR:   return "memory parity error";
        case MB_EX_GATEWAY_PATH_UNAVAIL:  return "gateway path unavailable";
        case MB_EX_GATEWAY_TARGET_FAIL:   return "gateway target failed to respond";
        default:                          return "vendor-defined exception";
    }
}
const char *mb_fc_name(uint8_t fc) {
    switch (fc & 0x7Fu) {
        case 0x01: return "Read Coils";
        case 0x02: return "Read Discrete Inputs";
        case 0x03: return "Read Holding Registers";
        case 0x04: return "Read Input Registers";
        case 0x05: return "Write Single Coil";
        case 0x06: return "Write Single Register";
        case 0x0F: return "Write Multiple Coils";
        case 0x10: return "Write Multiple Registers";
        case 0x17: return "Read/Write Multiple Registers";
        default:   return "User/vendor FC";
    }
}
