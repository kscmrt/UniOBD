/*
 * Virtual VAG KW1281 module for tests and the simulator.
 *
 * Event driven: the harness passes every byte the tester sends (not the echo)
 * to kwecu_byte(); the module answers through push(), giving the time each of
 * its bytes reaches the tester. kwecu_wake() is called when the harness has
 * decoded the module's address from a 5-baud init at the module's baud.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define KWECU_QUEUE 16
#define KWECU_BLK 40

typedef struct {
    /* setup */
    uint8_t addr;
    uint32_t baud;
    const char *ident[4];
    int ident_n;
    uint16_t dtc[8];
    uint8_t dtc_el[8];
    int dtc_n;
    void (*push)(void *ctx, uint8_t b, uint32_t at);
    void *ctx;

    /* state */
    int state;            /* 0 off, 1 wait ~KB2, 2 sending, 3 receiving */
    uint8_t counter;
    uint8_t q[KWECU_QUEUE][KWECU_BLK]; /* blocks to send: len, cnt, title, data.., 03 */
    int q_head, q_tail;
    int tx_pos;           /* byte of q[q_head] awaiting its complement */
    uint8_t rx[KWECU_BLK];
    int rx_n;
    int pings, groups_read, clears;
} kwecu_t;

/* Module saw its address: answer 55 01 8A. */
void kwecu_wake(kwecu_t *m, uint32_t now);

/* Byte from the tester. */
void kwecu_byte(kwecu_t *m, uint8_t b, uint32_t now);

/* Measuring group data (4 x formula, a, b); live values from 'now'. */
int kwecu_group(uint8_t group, uint32_t now, uint8_t *out);
