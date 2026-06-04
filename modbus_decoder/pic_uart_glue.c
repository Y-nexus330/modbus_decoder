/*
 * pic_uart_glue.c
 * -----------------------------------------------------------------------------
 *  EXAMPLE wiring of an EUSART/UART receive path into the Modbus RTU decoder.
 *  This file is illustrative — your existing transport probably already does
 *  most of this; the goal is to show clearly where mb_feed_frame() drops in.
 *
 *  Pattern shown here is the classic Modbus RTU receive recipe:
 *    1. EUSART RX ISR pushes every byte into a flat buffer and re-arms a
 *       "inter-character" timer (3.5 character-times at the configured baud).
 *    2. When the timer fires the buffer is marked complete: that's the end of
 *       a frame. Main loop sees the flag and hands the buffer to the decoder.
 *    3. UART error flags (overrun/framing) reset the buffer and raise
 *       MB_ERR_FRAMING via the decoder error callback so application code has
 *       a single place to react to bus problems.
 *
 *  This is annotated rather than tied to a specific PIC family because the
 *  exact SFR names differ. The structure is identical on PIC16F1, PIC18F,
 *  PIC18F-Q43 (with DMA), and dsPIC33.
 * -----------------------------------------------------------------------------
 */

#include <xc.h>            /* family header from MPLAB X */
#include <stdint.h>
#include <stdbool.h>
#include "modbus_rtu.h"

/* ---------- tunables ---------------------------------------------------- */
#define MB_RX_BUF_SZ        256u    /* matches Modbus max frame */
#define MY_SLAVE_ADDR       0x01u
#define MB_ROLE             MB_ROLE_SLAVE   /* or MB_ROLE_MASTER / SNIFFER */

/* ---------- module-static buffer + flags -------------------------------- */
static volatile uint8_t  rx_buf[MB_RX_BUF_SZ];
static volatile uint16_t rx_len = 0;
static volatile bool     rx_frame_ready  = false;
static volatile bool     rx_uart_error   = false;

/* ---------- UART receive ISR -------------------------------------------- */
/* Replace RCxIF, RCxREG, OERR, FERR with the names from your part's header. */
void __interrupt() uart_rx_isr(void)
{
    if (PIR3bits.RC1IF) {                 /* EUSART1 RX flag */
        if (RC1STAbits.OERR || RC1STAbits.FERR) {
            (void)RC1REG;                 /* clear by reading */
            RC1STAbits.CREN = 0;          /* toggle to clear OERR */
            RC1STAbits.CREN = 1;
            rx_uart_error = true;
            rx_len = 0;                   /* abandon current frame */
            return;
        }
        if (rx_len < MB_RX_BUF_SZ) {
            rx_buf[rx_len++] = RC1REG;
        } else {
            (void)RC1REG;                 /* silently drop overflow */
        }
        /* Re-arm 3.5-char silence timer. With Timer2 at 1us tick and 19200/8/N/1,
         * a character is 11/19200 = 573 us, so 3.5 chars ~= 2007 us.
         * Load TMR2 so it rolls over to PR2 in ~2 ms.                       */
        TMR2  = 0;
        PIR1bits.TMR2IF = 0;
        PIE1bits.TMR2IE = 1;
    }
}

/* ---------- 3.5-char silence timer ISR ---------------------------------- */
void __interrupt() t35_isr(void)
{
    if (PIR1bits.TMR2IF && PIE1bits.TMR2IE) {
        PIE1bits.TMR2IE  = 0;
        PIR1bits.TMR2IF  = 0;
        if (rx_len >= 4u) rx_frame_ready = true;  /* end of frame */
        else              rx_len = 0;
    }
}

/* ---------- application-layer callbacks --------------------------------- */
static void on_event(const mb_pdu_t *p, void *ctx)
{
    (void)ctx;
    if (p->is_exception) {
        /* peer reported an exception - log it or signal application */
        /* exception_code is the spec value, mb_exception_str() decodes it */
        return;
    }
    switch (p->fc) {
        case 0x03: /* Read Holding Registers */
            if (p->is_response) {
                /* p->u.read_resp.quantity registers in p->u.read_resp.data */
                /* extract with mb_get_register(p, idx) */
            } else {
                /* master is asking for p->u.read_req.quantity regs from
                 * p->u.read_req.start_addr - copy them into the response  */
            }
            break;
        case 0x06: /* Write Single Register */
            /* p->u.write_single.reg_addr / .value */
            break;
        case 0x10: /* Write Multiple Registers */
            if (!p->is_response) {
                /* p->u.write_multi_req.quantity, .data point at the new vals */
            }
            break;
        default:
            break;
    }
}

static void on_error(mb_status_t st, const uint8_t *frame, uint16_t len, void *ctx)
{
    (void)frame; (void)len; (void)ctx;
    /* Centralised fault handling. Examples:
     *   - MB_ERR_BAD_CRC, MB_ERR_FRAMING      -> increment bus-error counter
     *   - MB_ERR_TOO_SHORT, MB_ERR_TOO_LONG   -> almost always EMI / wiring
     *   - MB_ERR_UNKNOWN_FC                   -> send Illegal Function reply
     */
    (void)st;
}

/* ---------- one-time init + main pump ----------------------------------- */
void modbus_init(void)
{
    mb_init(MY_SLAVE_ADDR);
    mb_set_event_cb(on_event, (void*)0);
    mb_set_error_cb(on_error, (void*)0);
    /* configure EUSART and Timer2 here, then enable interrupts */
}

/* Call this from your main loop. It is the *only* place the decoder runs;
 * everything in ISR context is buffer plumbing.                            */
void modbus_poll(void)
{
    if (rx_uart_error) {
        rx_uart_error = false;
        on_error(MB_ERR_FRAMING, (const uint8_t*)0, 0, (void*)0);
    }
    if (rx_frame_ready) {
        /* Snapshot length, then release the buffer for the next frame.
         * The decoder doesn't need the buffer after the callback returns. */
        uint16_t len = rx_len;
        rx_frame_ready = false;
        rx_len = 0;
        (void)mb_feed_frame((const uint8_t*)rx_buf, len, MB_ROLE);
    }
}
