#include "kwecu.h"

#include <string.h>

#define BYTE_GAP 2 /* ms between the module's bytes and its complements */

static void queue_block(kwecu_t *m, uint8_t title, const uint8_t *d, int n)
{
    uint8_t *b = m->q[m->q_tail++ % KWECU_QUEUE];
    b[0] = (uint8_t)(n + 3);
    b[1] = 0; /* counter filled when sent */
    b[2] = title;
    if (n) memcpy(b + 3, d, n);
    b[3 + n] = 0x03;
}

/* Start sending the next queued block (or an ACK if none). */
static void send_next(kwecu_t *m, uint32_t now)
{
    if (m->q_head == m->q_tail) queue_block(m, 0x09, NULL, 0);
    uint8_t *b = m->q[m->q_head % KWECU_QUEUE];
    b[1] = m->counter++;
    m->state = 2;
    m->tx_pos = 0;
    m->push(m->ctx, b[0], now + BYTE_GAP);
}

void kwecu_wake(kwecu_t *m, uint32_t now)
{
    m->push(m->ctx, 0x55, now + 260);
    m->push(m->ctx, 0x01, now + 270);
    m->push(m->ctx, 0x8A, now + 280);
    m->state = 1;
    m->q_head = m->q_tail = 0;
    m->counter = 1;
}

int kwecu_group(uint8_t group, uint32_t now, uint8_t *o)
{
    uint32_t w = (now / 100) % 200;
    if (w >= 100) w = 199 - w;
    switch (group) {
    case 1: { /* rpm, coolant, lambda, basic setting bits */
        uint8_t d[12] = {1, 200, (uint8_t)(20 + w / 5), 5, 10, 183, 20, 128, (uint8_t)(120 + w % 16), 16, 0, 0};
        memcpy(o, d, 12);
        return 12;
    }
    case 2: { /* rpm, load %, injection ms, MAF */
        uint8_t d[12] = {1, 200, (uint8_t)(20 + w / 5), 2, 250, (uint8_t)(10 + w / 4), 15, 10, (uint8_t)(25 + w / 10), 25, 50, (uint8_t)(2 + w / 20)};
        memcpy(o, d, 12);
        return 12;
    }
    case 4: { /* rpm, battery V, coolant, intake air */
        uint8_t d[12] = {1, 200, (uint8_t)(20 + w / 5), 6, 100, 140, 5, 10, 183, 5, 10, 122};
        memcpy(o, d, 12);
        return 12;
    }
    default:
        return 0;
    }
}

/* A complete block from the tester. */
static void on_block(kwecu_t *m, uint32_t now)
{
    uint8_t title = m->rx[2];
    const uint8_t *d = m->rx + 3;
    int n = m->rx[0] - 3;
    m->counter = (uint8_t)(m->rx[1] + 1);
    m->rx_n = 0;
    switch (title) {
    case 0x09: /* tester's ACK: next queued block, or ACK back (ping-pong) */
        if (m->q_head == m->q_tail) m->pings++;
        break;
    case 0x07: { /* read faults, 4 per block */
        uint8_t blk[12];
        int k = 0;
        if (m->dtc_n == 0) {
            uint8_t none[3] = {0xFF, 0xFF, 0x88};
            queue_block(m, 0xFC, none, 3);
            break;
        }
        for (int i = 0; i < m->dtc_n; i++) {
            blk[k++] = (uint8_t)(m->dtc[i] >> 8);
            blk[k++] = (uint8_t)m->dtc[i];
            blk[k++] = m->dtc_el[i];
            if (k == 12 || i == m->dtc_n - 1) {
                queue_block(m, 0xFC, blk, k);
                k = 0;
            }
        }
        break;
    }
    case 0x05: { /* clear faults; answers with the remaining list (none) */
        uint8_t none[3] = {0xFF, 0xFF, 0x88};
        m->dtc_n = 0;
        m->clears++;
        queue_block(m, 0xFC, none, 3);
        break;
    }
    case 0x29: {
        uint8_t g[12];
        int len = n >= 1 ? kwecu_group(d[0], now, g) : 0;
        if (len) {
            queue_block(m, 0xE7, g, len);
            m->groups_read++;
        } else {
            queue_block(m, 0x0A, NULL, 0); /* NAK: group not available */
        }
        break;
    }
    case 0x2B: { /* login: 0x1122 accepted */
        if (n >= 2 && d[0] == 0x11 && d[1] == 0x22) break; /* ACK only */
        queue_block(m, 0x0A, NULL, 0);
        break;
    }
    case 0x10: { /* recode: echoes updated coding ID */
        if (n >= 2) {
            uint8_t id[8] = {'C', 'O', 'D', 'E', ' ', d[0], d[1], 0};
            queue_block(m, 0xF6, id, 5);
        } else {
            queue_block(m, 0x0A, NULL, 0);
        }
        break;
    }
    case 0x21: { /* adaptation read */
        if (n >= 1) {
            uint8_t resp[3] = {d[0], 0x00, 0x0A};
            queue_block(m, 0xE6, resp, 3);
        } else {
            queue_block(m, 0x0A, NULL, 0);
        }
        break;
    }
    case 0x22:
    case 0x2A: { /* adaptation test / save */
        if (n >= 3) {
            uint8_t resp[3] = {d[0], d[1], d[2]};
            queue_block(m, 0xE6, resp, 3);
        } else {
            queue_block(m, 0x0A, NULL, 0);
        }
        break;
    }
    case 0x06: /* end of session */
        m->state = 0;
        return;
    default:
        queue_block(m, 0x0A, NULL, 0);
        break;
    }
    send_next(m, now);
}

void kwecu_byte(kwecu_t *m, uint8_t b, uint32_t now)
{
    switch (m->state) {
    case 1: /* ~KB2 from the tester: identification follows */
        if (b != 0x75) return;
        for (int i = 0; i < m->ident_n; i++)
            queue_block(m, 0xF6, (const uint8_t *)m->ident[i], (int)strlen(m->ident[i]));
        send_next(m, now + 30);
        return;
    case 2: { /* complement of our byte */
        uint8_t *blk = m->q[m->q_head % KWECU_QUEUE];
        if (b != (uint8_t)~blk[m->tx_pos]) return; /* wrong: tester will time out */
        m->tx_pos++;
        m->push(m->ctx, blk[m->tx_pos], now + BYTE_GAP);
        if (m->tx_pos == blk[0]) { /* that was the 03 end byte: tester's turn */
            m->q_head++;
            m->state = 3;
            m->rx_n = 0;
        }
        return;
    }
    case 3: /* tester's block */
        if (m->rx_n < KWECU_BLK) m->rx[m->rx_n++] = b;
        if (m->rx_n >= 1 && m->rx_n == m->rx[0] + 1) { /* end byte received */
            on_block(m, now);
            return;
        }
        m->push(m->ctx, (uint8_t)~b, now + BYTE_GAP);
        return;
    default:
        return;
    }
}
