/*
 * captured_frames.h
 * -----------------------------------------------------------------------------
 *  Test vectors for the decoder.
 *
 *  Group A: REAL frames lifted verbatim out of the user's production log
 *           captures (the "Error 210 Brake drive Error..." capture).  These
 *           have valid CRCs and exercise the FC03 and FC16 paths against the
 *           same slave (0x01) the production firmware talks to.
 *
 *  Group B: SYNTHETIC frames that exercise every error branch the decoder
 *           can take.  CRCs were computed with the same mb_crc16() used by
 *           the decoder, so "valid CRC" cases really are valid.
 * -----------------------------------------------------------------------------
 */
#ifndef CAPTURED_FRAMES_H
#define CAPTURED_FRAMES_H

#include <stdint.h>
#include <stddef.h>
#include "../modbus_rtu.h"

typedef struct {
    const char    *name;       /* short description */
    const uint8_t *bytes;
    uint16_t       len;
    mb_role_t      role;       /* how to interpret */
    mb_status_t    expect;     /* expected return code */
    uint8_t        expect_fc;  /* expected decoded FC (ignored on error) */
    bool           expect_exception;
} mb_test_vector_t;

/* ============== Group A : real frames from production capture =========== */

/* FC03 request: read 3 registers starting at 0x1879 (slave 0x01).
 * Source: "Error 210 Brake drive Error rst display.txt" line 3.            */
static const uint8_t F_A1[] = { 0x01,0x03,0x18,0x79,0x00,0x03,0xD2,0xB2 };

/* FC03 response: 3 registers = 0x0003, 0x0000, 0x0032 (slave 0x01).
 * Source: same file line 4 (first segment).                                */
static const uint8_t F_A2[] = { 0x01,0x03,0x06,0x00,0x03,0x00,0x00,0x00,0x32,0xE4,0xA0 };

/* FC03 request: read 0x53 (=83) registers starting at 0x13F9.
 * Source: many lines, e.g. line 7.                                          */
static const uint8_t F_A3[] = { 0x01,0x03,0x13,0xF9,0x00,0x53,0xD1,0x42 };

/* FC03 response: 1 register = 0x0001.
 * Source: 2118 PLC log line 2 (first segment "01 03 02 00 01 79 84").       */
static const uint8_t F_A4[] = { 0x01,0x03,0x02,0x00,0x01,0x79,0x84 };

/* FC16 request: write 17 registers starting at 0x13EB.
 * Source: "Error 210 Brake drive Error..." line 5.                         */
static const uint8_t F_A5[] = {
    0x01,0x10,0x13,0xEB,0x00,0x11,0x22,
    0x00,0x00,0x38,0x63,0x00,0x02,0x00,0x00,
    0x0C,0x07,0x14,0x15,0x00,0x01,0x00,0x00,
    0x00,0x00,0x00,0x00,0x28,0x02,0x00,0x64,
    0x00,0x00,0x57,0x6E,0xFF,0xFF,0xFF,0xFF,
    0x00,0x00,
    0x7B,0x50
};

/* FC16 response: echo of addr 0x13EB + qty 0x0011.
 * Source: "Error 210 Brake drive Error..." line 6 ("01 10 13 EB 00 11 74 B5"). */
static const uint8_t F_A6[] = { 0x01,0x10,0x13,0xEB,0x00,0x11,0x74,0xB5 };

/* ============== Group B : synthetic edge cases ========================== */

/* Exception PDU: slave 0x01, FC03 -> illegal data address (0x02).
 * CRC of {0x01,0x83,0x02} = 0xF1C0 -> wire 0xC0 (lo) 0xF1 (hi).            */
static const uint8_t F_B1[] = { 0x01,0x83,0x02,0xC0,0xF1 };

/* Exception PDU: slave 0x01, FC16 -> server device busy (0x06).
 * CRC of {0x01,0x90,0x06} = 0x02CC -> wire 0xCC 0x02.                      */
static const uint8_t F_B2[] = { 0x01,0x90,0x06,0xCC,0x02 };

/* Bad CRC: same payload as F_A4 but last byte mutated. */
static const uint8_t F_B3[] = { 0x01,0x03,0x02,0x00,0x01,0x79,0x00 };

/* Frame too short (only 3 bytes). */
static const uint8_t F_B4[] = { 0x01,0x03,0x00 };

/* FC03 request with quantity = 0 (illegal).
 * CRC of {0x01,0x03,0x00,0x00,0x00,0x00} = 0xCA45 -> wire 0x45 0xCA.       */
static const uint8_t F_B5[] = { 0x01,0x03,0x00,0x00,0x00,0x00,0x45,0xCA };

/* FC03 response with inconsistent byte count (BC=4, only 2 data bytes).
 * CRC of {0x01,0x03,0x04,0x00,0x01} = 0x8599 -> wire 0x99 0x85.            */
static const uint8_t F_B6[] = { 0x01,0x03,0x04,0x00,0x01,0x99,0x85 };

/* FC06 write single: addr 0x0001 = 0x1234.
 * CRC of {0x01,0x06,0x00,0x01,0x12,0x34} = 0x7DD5 -> wire 0xD5 0x7D.       */
static const uint8_t F_B7[] = { 0x01,0x06,0x00,0x01,0x12,0x34,0xD5,0x7D };

/* Unknown FC 0x42 (no built-in, no handler registered).
 * CRC of {0x01,0x42,0xAA} = 0xDF90 -> wire 0x90 0xDF.                      */
static const uint8_t F_B8[] = { 0x01,0x42,0xAA,0x90,0xDF };

/* ============== Vector table ============================================ */

static const mb_test_vector_t MB_TEST_VECTORS[] = {
    /* name                              bytes  len           role            expect              fc    ex   */
    { "A1 FC03 req  addr=0x1879 qty=3", F_A1, sizeof F_A1, MB_ROLE_SLAVE,  MB_OK,                0x03, false },
    { "A2 FC03 resp 3 regs",            F_A2, sizeof F_A2, MB_ROLE_MASTER, MB_OK,                0x03, false },
    { "A3 FC03 req  addr=0x13F9 qty=83",F_A3, sizeof F_A3, MB_ROLE_SLAVE,  MB_OK,                0x03, false },
    { "A4 FC03 resp 1 reg=0x0001",      F_A4, sizeof F_A4, MB_ROLE_MASTER, MB_OK,                0x03, false },
    { "A5 FC16 req  addr=0x13EB qty=17",F_A5, sizeof F_A5, MB_ROLE_SLAVE,  MB_OK,                0x10, false },
    { "A6 FC16 resp addr=0x13EB qty=17",F_A6, sizeof F_A6, MB_ROLE_MASTER, MB_OK,                0x10, false },
    { "B1 Exception FC03 / EX 0x02",    F_B1, sizeof F_B1, MB_ROLE_MASTER, MB_OK,                0x03, true  },
    { "B2 Exception FC16 / EX 0x06",    F_B2, sizeof F_B2, MB_ROLE_MASTER, MB_OK,                0x10, true  },
    { "B3 Bad CRC",                     F_B3, sizeof F_B3, MB_ROLE_MASTER, MB_ERR_BAD_CRC,       0x00, false },
    { "B4 Too short (3 bytes)",         F_B4, sizeof F_B4, MB_ROLE_SLAVE,  MB_ERR_TOO_SHORT,     0x00, false },
    { "B5 FC03 req qty=0",              F_B5, sizeof F_B5, MB_ROLE_SLAVE,  MB_ERR_BAD_QUANTITY,  0x00, false },
    { "B6 FC03 resp BC mismatch",       F_B6, sizeof F_B6, MB_ROLE_MASTER, MB_ERR_BAD_BYTECOUNT, 0x00, false },
    { "B7 FC06 write addr=1 val=0x1234",F_B7, sizeof F_B7, MB_ROLE_SLAVE,  MB_OK,                0x06, false },
    { "B8 Unknown FC 0x42",             F_B8, sizeof F_B8, MB_ROLE_SLAVE,  MB_ERR_UNKNOWN_FC,    0x00, false },
};

#define MB_TEST_VECTORS_N  (sizeof(MB_TEST_VECTORS)/sizeof(MB_TEST_VECTORS[0]))

#endif /* CAPTURED_FRAMES_H */
