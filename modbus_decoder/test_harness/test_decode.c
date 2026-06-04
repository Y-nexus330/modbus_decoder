/*
 * test_decode.c
 * -----------------------------------------------------------------------------
 *  Host-side test harness for the Modbus RTU decoder.
 *
 *  Compiles with any C99 compiler (gcc/clang/MSVC); does NOT use any PIC
 *  headers, so it runs on your development PC and provides the "captured
 *  frame set that proves the decoder works" deliverable from the spec.
 *
 *  Build (Linux/macOS or MSYS):
 *      gcc -std=c99 -Wall -Wextra -I.. test_decode.c \
 *          ../modbus_rtu.c ../modbus_rtu_crc.c -o test_decode
 *
 *  Build (Windows / MSVC):
 *      cl /I.. test_decode.c ..\modbus_rtu.c ..\modbus_rtu_crc.c
 *
 *  Run:
 *      ./test_decode
 *
 *  Output: per-vector decoded view + PASS/FAIL summary. The harness returns
 *  exit code 0 iff every vector matched its expected status.
 * -----------------------------------------------------------------------------
 */

#include <stdio.h>
#include <string.h>
#include "../modbus_rtu.h"
#include "captured_frames.h"

/* ---------- callbacks capture the last event/error so the test can verify */
typedef struct {
    int      event_count;
    int      error_count;
    mb_pdu_t last_pdu;
    mb_status_t last_error;
} capture_t;

static capture_t g_cap;

static void hex_dump(const uint8_t *b, uint16_t n) {
    uint16_t i;
    for (i = 0; i < n; ++i) printf("%02X ", b[i]);
}

static void on_event(const mb_pdu_t *p, void *ctx) {
    (void)ctx;
    g_cap.event_count++;
    g_cap.last_pdu = *p;
    printf("    EVENT: slave=0x%02X  fc=0x%02X (%s)  %s%s\n",
           p->slave, p->fc, mb_fc_name(p->fc),
           p->is_response ? "RESPONSE" : "REQUEST",
           p->is_exception ? "  [EXCEPTION]" : "");

    if (p->is_exception) {
        printf("           exception 0x%02X (%s)\n",
               p->exception_code, mb_exception_str(p->exception_code));
        return;
    }

    switch (p->fc) {
        case 0x03: case 0x04:
            if (p->is_response) {
                uint16_t i;
                printf("           %u registers: ", p->u.read_resp.quantity);
                for (i = 0; i < p->u.read_resp.quantity; ++i)
                    printf("[%u]=0x%04X ", i, mb_get_register(p, i));
                printf("\n");
            } else {
                printf("           start=0x%04X qty=%u\n",
                       p->u.read_req.start_addr, p->u.read_req.quantity);
            }
            break;
        case 0x06:
            printf("           addr=0x%04X value=0x%04X\n",
                   p->u.write_single.reg_addr, p->u.write_single.value);
            break;
        case 0x10:
            if (p->is_response) {
                printf("           ack: start=0x%04X qty=%u\n",
                       p->u.write_multi_resp.start_addr,
                       p->u.write_multi_resp.quantity);
            } else {
                uint16_t i;
                printf("           start=0x%04X qty=%u BC=%u  data:",
                       p->u.write_multi_req.start_addr,
                       p->u.write_multi_req.quantity,
                       p->u.write_multi_req.byte_count);
                for (i = 0; i < p->u.write_multi_req.quantity && i < 6; ++i)
                    printf(" [%u]=0x%04X", i, mb_get_register(p, i));
                if (p->u.write_multi_req.quantity > 6) printf(" ...");
                printf("\n");
            }
            break;
        default: break;
    }
}

static void on_error(mb_status_t st, const uint8_t *frame, uint16_t len, void *ctx) {
    (void)frame; (void)len; (void)ctx;
    g_cap.error_count++;
    g_cap.last_error = st;
    printf("    ERROR: %s\n", mb_status_str(st));
}

/* ---------- CRC self-check (sanity for the embedded vectors) ----------- */
static int crc_selfcheck(void) {
    /* The real frames' CRCs come from a live system; recomputing them with
     * mb_crc16() should yield the same trailing bytes. If this fails the
     * CRC implementation is broken — bail before running the full harness. */
    size_t i;
    int    bad = 0;
    for (i = 0; i < MB_TEST_VECTORS_N; ++i) {
        const mb_test_vector_t *v = &MB_TEST_VECTORS[i];
        uint16_t calc, rx;
        if (v->expect == MB_ERR_BAD_CRC || v->expect == MB_ERR_TOO_SHORT) continue;
        calc = mb_crc16(v->bytes, (uint16_t)(v->len - 2u));
        rx   = (uint16_t)v->bytes[v->len - 2] | ((uint16_t)v->bytes[v->len - 1] << 8);
        if (calc != rx) {
            printf("  CRC self-check FAILED on '%s': calc=0x%04X wire=0x%04X\n",
                   v->name, calc, rx);
            bad++;
        }
    }
    if (bad) printf("  -> %d vector(s) have stale CRCs; fix them.\n", bad);
    else     printf("  CRC self-check: all reference frames OK.\n");
    return bad;
}

int main(void) {
    size_t i;
    int    pass = 0, fail = 0;

    printf("Modbus RTU decoder test harness\n");
    printf("================================\n\n");

    if (crc_selfcheck() != 0) return 1;
    printf("\n");

    mb_init(0); /* 0 = no address filter; treat all frames as candidates */
    mb_set_event_cb(on_event, NULL);
    mb_set_error_cb(on_error, NULL);

    for (i = 0; i < MB_TEST_VECTORS_N; ++i) {
        const mb_test_vector_t *v = &MB_TEST_VECTORS[i];
        mb_status_t st;
        bool ok;

        memset(&g_cap, 0, sizeof g_cap);

        printf("[%2zu] %s\n", i + 1, v->name);
        printf("    bytes (%u): ", v->len); hex_dump(v->bytes, v->len); printf("\n");

        st = mb_feed_frame(v->bytes, v->len, v->role);

        ok = (st == v->expect);
        if (ok && st == MB_OK) {
            if (g_cap.last_pdu.fc != v->expect_fc) ok = false;
            if (g_cap.last_pdu.is_exception != v->expect_exception) ok = false;
        }

        if (ok) { printf("    => PASS (status=%s)\n\n", mb_status_str(st)); pass++; }
        else    { printf("    => FAIL (status=%s, expected=%s)\n\n",
                         mb_status_str(st), mb_status_str(v->expect)); fail++; }
    }

    printf("================================\n");
    printf("Summary: %d passed, %d failed (of %zu)\n", pass, fail, MB_TEST_VECTORS_N);
    return fail == 0 ? 0 : 2;
}
